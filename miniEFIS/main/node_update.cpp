#include "node_update.h"

#include "can_bus.h"

#include "miniefis/protocol.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "node_update";

static const int TASK_PRIORITY = 2;     /* below the IMU task */
static const int TASK_STACK_BYTES = 4096;

/* How long the new application has to be heard from. */
static const int64_t HEARTBEAT_WAIT_US = 5 * 1000 * 1000;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static node_update_status_t s_status;

static uint8_t *s_image = NULL;
static size_t s_length = 0;
static node_update::ImageInfo s_info;

/* ---- the CAN driver, as the updater sees it ------------------------------ */

class CanLink final : public node_update::Link
{
public:
    bool send(const node_update::Frame &frame, uint32_t wait_ms) override
    {
        return can_bus_send(frame.id, frame.data, frame.len, wait_ms);
    }

    bool receive(node_update::Frame &frame, uint32_t timeout_ms) override
    {
        can_frame_t in;

        if(!can_bus_boot_response(&in, timeout_ms))
            return false;

        frame.id = in.id;
        frame.len = in.len;
        memcpy(frame.data, in.data, sizeof(frame.data));
        return true;
    }

    void discard_received() override { can_bus_boot_flush(); }
    void abandon_sends() override { can_bus_send_abandon(); }
    uint32_t now_ms() override { return (uint32_t)(esp_timer_get_time() / 1000); }
};

/* ---- progress, for the page ---------------------------------------------- */

class StatusProgress final : public node_update::Progress
{
public:
    void report(node_update::Phase phase, uint8_t percent, const char *text) override
    {
        portENTER_CRITICAL(&s_lock);
        s_status.phase = phase;
        s_status.percent = percent;
        strlcpy(s_status.message, text, sizeof(s_status.message));
        portEXIT_CRITICAL(&s_lock);

        if(phase == node_update::Phase::Failed)
            ESP_LOGE(TAG, "node %u: %s", s_status.node, text);
        else if(phase != node_update::Phase::Writing || percent % 25 == 0 ||
                strstr(text, "again") != NULL)
            ESP_LOGI(TAG, "node %u: %s", s_status.node, text);
    }
};

static void set_message(const char *text)
{
    portENTER_CRITICAL(&s_lock);
    strlcpy(s_status.message, text, sizeof(s_status.message));
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "%s", text);
}

/* The new application's heartbeat: running, with the image's version. */
static bool heard_new_application(uint8_t node)
{
    static can_data_t data;     /* large: kept off the task's stack */

    const int64_t end_us = esp_timer_get_time() + HEARTBEAT_WAIT_US;
    const uint16_t expected = (uint16_t)((s_info.major << 8) | s_info.minor);

    while(esp_timer_get_time() < end_us)
    {
        vTaskDelay(pdMS_TO_TICKS(250));
        can_bus_get(&data);

        const can_node_t &heard = data.node[node];

        if(can_fresh(&heard.stamp, esp_timer_get_time(), CAN_PERIOD_HEARTBEAT_MS) &&
           heard.state != 0 && heard.firmware == expected)
            return true;
    }

    return false;
}

static void update_task(void *argument)
{
    const uint8_t node = (uint8_t)(uintptr_t)argument;

    static CanLink link;
    static StatusProgress progress;
    static node_update::Updater updater(link, progress);

    if(updater.run(node, node_update_device_type(node), s_image, s_length))
    {
        char text[sizeof(s_status.message)];

        if(heard_new_application(node))
            snprintf(text, sizeof(text), "updated, node %u running %u.%u", node,
                     s_info.major, s_info.minor);
        else
            snprintf(text, sizeof(text), "written and verified, but no heartbeat from "
                     "the new application yet - see the CAN bus nodes");
        set_message(text);
    }

    free(s_image);
    s_image = NULL;

    portENTER_CRITICAL(&s_lock);
    s_status.busy = false;
    portEXIT_CRITICAL(&s_lock);

    vTaskDelete(NULL);
}

/* ---- interface ------------------------------------------------------------ */

uint8_t node_update_device_type(uint8_t node)
{
    switch(node)
    {
    case protocol::NODE_AIR_DATA:   return protocol::DEVICE_TYPE_AIR_DATA;
    case protocol::NODE_ENGINE_1:
    case protocol::NODE_ENGINE_2:   return protocol::DEVICE_TYPE_ENGINE;
    default:                        return 0;
    }
}

const char *node_update_start(uint8_t node, uint8_t *image, size_t length)
{
    const uint8_t device_type = node_update_device_type(node);

    if(device_type == 0)
    {
        free(image);
        return "that node has no bootloader to update through";
    }

    node_update::ImageInfo info;
    const char *problem = node_update::check_image(image, length, device_type, &info);

    if(problem != NULL)
    {
        free(image);
        return problem;
    }

    can_bus_stats_t bus;
    can_bus_get_stats(&bus);

    if(bus.state != CAN_BUS_RUNNING && bus.state != CAN_BUS_ERROR_PASSIVE)
    {
        free(image);
        return "the CAN bus is not running";
    }

    portENTER_CRITICAL(&s_lock);
    const bool was_busy = s_status.busy;
    s_status.busy = true;
    portEXIT_CRITICAL(&s_lock);

    if(was_busy)
    {
        free(image);
        return "an update is already running";
    }

    s_image = image;
    s_length = length;
    s_info = info;

    char version[sizeof(s_status.image_version)];
    snprintf(version, sizeof(version), info.build[0] ? "%u.%u.%u (%s)" : "%u.%u.%u",
             info.major, info.minor, info.patch, info.build);

    portENTER_CRITICAL(&s_lock);
    s_status.node = node;
    s_status.phase = node_update::Phase::Waiting;
    s_status.percent = 0;
    s_status.image_bytes = (uint32_t)length;
    strlcpy(s_status.image_version, version, sizeof(s_status.image_version));
    s_status.message[0] = '\0';
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG, "node %u: image %s, %u bytes", node, version, (unsigned)length);

    if(xTaskCreate(update_task, "node_update", TASK_STACK_BYTES,
                   (void *)(uintptr_t)node, TASK_PRIORITY, NULL) != pdPASS)
    {
        free(s_image);
        s_image = NULL;

        portENTER_CRITICAL(&s_lock);
        s_status.busy = false;
        s_status.phase = node_update::Phase::Failed;
        portEXIT_CRITICAL(&s_lock);

        return "could not start the update task";
    }

    return NULL;
}

bool node_update_busy(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool busy = s_status.busy;
    portEXIT_CRITICAL(&s_lock);

    return busy;
}

void node_update_get_status(node_update_status_t *out)
{
    if(out == NULL)
        return;

    portENTER_CRITICAL(&s_lock);
    *out = s_status;
    portEXIT_CRITICAL(&s_lock);
}
