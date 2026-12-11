#include "rsu_update.h"

#include "can_bus.h"

#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "rsu_update";

static const int TASK_PRIORITY = 2;     /* below the IMU task */
static const int TASK_STACK_BYTES = 4096;

/* ---- the unit's bootloader protocol (its docs/BOOTLOADER.md) ------------ */

static const uint8_t NODE_AIR_DATA = 3;
static const uint8_t DEVICE_AIR_DATA = 3;

static const uint32_t ID_BOOT_CMD = 0x740 + NODE_AIR_DATA;
static const uint32_t ID_BOOT_RSP = 0x750 + NODE_AIR_DATA;
static const uint32_t ID_BOOT_DATA = 0x760 + NODE_AIR_DATA;

enum {
    OP_ENTER = 0x01,
    OP_ERASE = 0x02,
    OP_WRITE = 0x03,
    OP_VERIFY = 0x04,
    OP_RUN = 0x05,
};

enum {
    ST_OK = 0,
    ST_TIMEOUT = 6,
    ST_BUSY = 8,
    ST_OVERRUN = 9,
};

static const uint8_t FLAG_APP_VALID = 0x01;
static const uint8_t FLAG_IN_BOOTLOADER = 0x02;

static const uint32_t BLOCK_BYTES = 1024;
static const int BLOCK_ATTEMPTS = 3;

/* Enter is repeated this often until the bootloader answers, for this
 * long: time enough to switch the unit off and on by hand. */
static const uint32_t ENTER_REPEAT_MS = 20;
static const uint32_t WAIT_FOR_BOOTLOADER_S = 30;

static const uint32_t ERASE_TIMEOUT_MS = 10000;    /* ~2 s for 56 KB */
static const uint32_t BLOCK_TIMEOUT_MS = 2000;
static const uint32_t COMMAND_TIMEOUT_MS = 1000;
static const uint32_t FRAME_QUEUE_WAIT_MS = 200;

/* How long the new application has to be heard from. */
static const int64_t HEARTBEAT_WAIT_US = 5 * 1000 * 1000;

/* The image header at 0x100 of the application (its common/include/image.h). */
static const size_t HEADER_OFFSET = 0x100;
static const size_t HEADER_BYTES = 36;
static const uint32_t HEADER_MAGIC = 0x5346454D;   /* "MEFS" */
static const uint16_t HEADER_VERSION = 1;
static const size_t CRC_FIELD_OFFSET = HEADER_OFFSET + 12;

static const char *const STATUS_NAMES[] = {
    "ok", "unknown command", "bad argument", "no session", "flash error",
    "not erased", "timeout", "invalid image",
    "busy - the unit reads an airspeed, it only updates on the ground",
    "data overrun",
};

static const char *const CHECK_NAMES[] = {
    "ok", "no header", "wrong device", "bad size", "bad vectors", "bad CRC",
};

/* ---- state ---------------------------------------------------------------- */

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static rsu_update_status_t s_status;
static bool s_busy = false;

static uint8_t *s_image = NULL;
static size_t s_length = 0;
static uint32_t s_image_crc = 0;
static uint8_t s_image_major = 0, s_image_minor = 0;

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static const char *status_name(uint8_t status)
{
    return status < sizeof(STATUS_NAMES) / sizeof(STATUS_NAMES[0])
               ? STATUS_NAMES[status] : "unknown status";
}

static void set_phase(rsu_update_phase_t phase, uint8_t percent,
                      const char *format, ...)
{
    char text[sizeof(s_status.message)];
    va_list args;

    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);

    portENTER_CRITICAL(&s_lock);
    s_status.phase = phase;
    s_status.percent = percent;
    memcpy(s_status.message, text, sizeof(text));
    portEXIT_CRITICAL(&s_lock);

    if(phase == RSU_UPDATE_FAILED)
        ESP_LOGE(TAG, "%s", text);
    else
        ESP_LOGI(TAG, "%s", text);
}

/* ---- the image ------------------------------------------------------------ */

/* zlib's CRC-32 of the image with its CRC field read as zero, as
 * tools/sign_image.py makes it. */
static uint32_t image_crc(const uint8_t *image, size_t length)
{
    static const uint8_t ZERO[4] = { 0, 0, 0, 0 };

    uint32_t crc = esp_rom_crc32_le(0, image, CRC_FIELD_OFFSET);
    crc = esp_rom_crc32_le(crc, ZERO, sizeof(ZERO));
    return esp_rom_crc32_le(crc, image + CRC_FIELD_OFFSET + 4,
                            length - CRC_FIELD_OFFSET - 4);
}

const char *rsu_update_check(const uint8_t *image, size_t length,
                                  char *version, size_t version_size)
{
    if(image == NULL || length < HEADER_OFFSET + HEADER_BYTES)
        return "too short to be an RSU image";

    const uint8_t *h = image + HEADER_OFFSET;

    if(get_u32(&h[0]) != HEADER_MAGIC || get_u16(&h[4]) != HEADER_VERSION)
        return "no image header - not the RSU's application "
               "(use rsu_app_signed.bin)";

    if(h[6] != DEVICE_AIR_DATA)
        return "an image for another device, not the RSU";

    if(get_u32(&h[8]) == 0)
        return "image not signed: use rsu_app_signed.bin, not "
               "rsu_app.bin";

    if(get_u32(&h[8]) != length || length % 8 != 0)
        return "image size differs from its header: truncated?";

    if(length > RSU_UPDATE_MAX_BYTES)
        return "image larger than the unit can hold";

    if(image_crc(image, length) != get_u32(&h[12]))
        return "image CRC wrong: corrupted file";

    if(version != NULL && version_size > 0)
    {
        char build[17];
        memcpy(build, &h[20], 16);
        build[16] = '\0';

        for(char *c = build; *c; c++)
            if(*c < ' ' || *c > '~' || *c == '"' || *c == '\\')
                *c = '?';

        snprintf(version, version_size, build[0] ? "%u.%u.%u (%s)" : "%u.%u.%u",
                 h[16], h[17], h[18], build);
    }

    return NULL;
}

/* ---- talking to the bootloader -------------------------------------------- */

static bool send_frame(uint32_t id, const uint8_t *data, uint8_t len)
{
    return can_bus_send(id, data, len, FRAME_QUEUE_WAIT_MS);
}

/* The next response to `op`, within timeout_ms. */
static bool response(uint8_t op, uint32_t timeout_ms, can_frame_t *out)
{
    const int64_t end_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000;

    for(;;)
    {
        const int64_t left_us = end_us - esp_timer_get_time();

        if(left_us <= 0)
            return false;

        const uint32_t wait_ms = (uint32_t)((left_us + 999) / 1000);

        if(!can_bus_boot_response(out, wait_ms))
            return false;

        if(out->id == ID_BOOT_RSP && out->len >= 2 && out->data[0] == op)
            return true;
    }
}

/* A command and its answer; NULL if it went well, else what went wrong
 * (into `problem`). */
static const char *command(uint8_t op, const uint8_t *payload, uint8_t length,
                           uint32_t timeout_ms, can_frame_t *rsp,
                           char *problem, size_t size)
{
    uint8_t frame[8] = { op };

    memset(rsp, 0, sizeof(*rsp));

    if(length > 0)
        memcpy(&frame[1], payload, length);

    can_bus_boot_flush();

    if(!send_frame(ID_BOOT_CMD, frame, (uint8_t)(1 + length)))
    {
        snprintf(problem, size, "command %u: could not send - CAN bus?", op);
        return problem;
    }

    if(!response(op, timeout_ms, rsp))
    {
        snprintf(problem, size, "no answer to command %u", op);
        return problem;
    }

    if(rsp->data[1] != ST_OK)
    {
        snprintf(problem, size, "command %u: %s", op, status_name(rsp->data[1]));
        return problem;
    }

    return NULL;
}

/* Until the bootloader answers: a running application restarts into it. */
static const char *enter(uint32_t *room, char *problem, size_t size)
{
    static const uint8_t ENTER[5] = { OP_ENTER, 'B', 'O', 'O', 'T' };

    set_phase(RSU_UPDATE_WAITING, 0,
              "waiting for the RSU's bootloader (up to %u s) - "
              "if nothing happens, switch the unit off and on",
              (unsigned)WAIT_FOR_BOOTLOADER_S);

    const int64_t end_us = esp_timer_get_time() +
                           (int64_t)WAIT_FOR_BOOTLOADER_S * 1000 * 1000;
    bool told = false;

    can_bus_boot_flush();

    while(esp_timer_get_time() < end_us)
    {
        /* Not waiting for room: with nobody acknowledging, the queue
         * fills, and that is just another Enter not heard. */
        (void)can_bus_send(ID_BOOT_CMD, ENTER, sizeof(ENTER), 0);

        can_frame_t rsp;

        if(!response(OP_ENTER, ENTER_REPEAT_MS, &rsp))
            continue;

        if(rsp.data[1] == ST_BUSY)
        {
            snprintf(problem, size, "the unit refused: %s", status_name(ST_BUSY));
            return problem;
        }

        if(rsp.data[1] != ST_OK || rsp.len < 8)
            continue;

        if(rsp.data[4] & FLAG_IN_BOOTLOADER)
        {
            if(rsp.data[5] != DEVICE_AIR_DATA)
            {
                snprintf(problem, size, "node %u is device type %u, not the "
                         "RSU", NODE_AIR_DATA, rsp.data[5]);
                return problem;
            }

            *room = (uint32_t)get_u16(&rsp.data[6]) * 1024;
            ESP_LOGI(TAG, "bootloader %u.%u, room for %lu KB, application %s",
                     rsp.data[2], rsp.data[3], (unsigned long)(*room / 1024),
                     (rsp.data[4] & FLAG_APP_VALID) ? "valid" : "not valid");
            return NULL;
        }

        if(!told)
        {
            ESP_LOGI(TAG, "application %u.%u answered, restarting into the "
                     "bootloader", rsp.data[2], rsp.data[3]);
            told = true;
        }
    }

    snprintf(problem, size, "no answer from the RSU's bootloader "
             "in %u s - is it connected? Switch it off and on while waiting",
             (unsigned)WAIT_FOR_BOOTLOADER_S);
    return problem;
}

/* One block: the Write, its data, and the CRC of what is now in flash.
 * `retry` says whether the block never reached the flash and may be
 * sent again. */
static const char *write_block(uint32_t offset, const uint8_t *block,
                               uint32_t length, bool *retry,
                               char *problem, size_t size)
{
    uint8_t cmd[8] = { OP_WRITE, 0 };
    put_u16(&cmd[2], (uint16_t)length);
    put_u32(&cmd[4], offset);

    *retry = true;
    can_bus_boot_flush();

    if(!send_frame(ID_BOOT_CMD, cmd, sizeof(cmd)))
    {
        snprintf(problem, size, "block at 0x%lx: could not send",
                 (unsigned long)offset);
        return problem;
    }

    for(uint32_t i = 0; i < length; i += 8)
    {
        const uint8_t n = (uint8_t)((length - i < 8) ? length - i : 8);

        if(!send_frame(ID_BOOT_DATA, block + i, n))
        {
            snprintf(problem, size, "block at 0x%lx: could not send",
                     (unsigned long)offset);
            return problem;
        }
    }

    can_frame_t rsp;

    if(!response(OP_WRITE, BLOCK_TIMEOUT_MS, &rsp))
    {
        snprintf(problem, size, "no answer to the block at 0x%lx",
                 (unsigned long)offset);
        return problem;
    }

    const uint8_t status = rsp.data[1];

    if(status != ST_OK)
    {
        *retry = (status == ST_TIMEOUT || status == ST_OVERRUN);
        snprintf(problem, size, "block at 0x%lx: %s", (unsigned long)offset,
                 status_name(status));
        return problem;
    }

    *retry = false;

    if(get_u32(&rsp.data[4]) != esp_rom_crc32_le(0, block, length))
    {
        snprintf(problem, size, "block at 0x%lx: CRC differs after writing",
                 (unsigned long)offset);
        return problem;
    }

    return NULL;
}

static const char *flash_image(char *problem, size_t size)
{
    uint32_t room = 0;
    can_frame_t rsp;

    if(enter(&room, problem, size) != NULL)
        return problem;

    if(s_length > room)
    {
        snprintf(problem, size, "image is %u bytes, the unit has room for %lu",
                 (unsigned)s_length, (unsigned long)room);
        return problem;
    }

    set_phase(RSU_UPDATE_ERASING, 0, "erasing");

    uint8_t erase[7] = { 0, 0, 0 };
    put_u32(&erase[3], (uint32_t)s_length);

    if(command(OP_ERASE, erase, sizeof(erase), ERASE_TIMEOUT_MS, &rsp,
               problem, size) != NULL)
        return problem;

    for(size_t offset = 0; offset < s_length; offset += BLOCK_BYTES)
    {
        const uint32_t length = (s_length - offset < BLOCK_BYTES)
                                    ? (uint32_t)(s_length - offset) : BLOCK_BYTES;

        for(int attempt = 1;; attempt++)
        {
            bool retry = false;

            if(write_block((uint32_t)offset, s_image + offset, length, &retry,
                           problem, size) == NULL)
                break;

            if(!retry || attempt >= BLOCK_ATTEMPTS)
                return problem;

            ESP_LOGW(TAG, "%s, again", problem);
        }

        const size_t done = offset + length;

        set_phase(RSU_UPDATE_WRITING, (uint8_t)(done * 100 / s_length),
                  "writing, %u of %u bytes", (unsigned)done, (unsigned)s_length);
    }

    set_phase(RSU_UPDATE_VERIFYING, 100, "verifying");

    if(command(OP_VERIFY, NULL, 0, COMMAND_TIMEOUT_MS * 2, &rsp,
               problem, size) != NULL)
    {
        const uint8_t check = rsp.data[2];

        if(rsp.data[1] != ST_OK &&
           check < sizeof(CHECK_NAMES) / sizeof(CHECK_NAMES[0]))
            snprintf(problem, size, "verify failed: %s", CHECK_NAMES[check]);

        return problem;
    }

    if(get_u32(&rsp.data[4]) != s_image_crc)
    {
        snprintf(problem, size, "verify: the unit's CRC %08lx is not the "
                 "image's %08lx", (unsigned long)get_u32(&rsp.data[4]),
                 (unsigned long)s_image_crc);
        return problem;
    }

    set_phase(RSU_UPDATE_STARTING, 100, "verified, starting it");

    if(command(OP_RUN, NULL, 0, COMMAND_TIMEOUT_MS, &rsp, problem, size) != NULL)
        return problem;

    return NULL;
}

/* The new application's heartbeat: running, with the image's version. */
static bool heard_new_application(void)
{
    const int64_t end_us = esp_timer_get_time() + HEARTBEAT_WAIT_US;
    const uint16_t expected = (uint16_t)((s_image_major << 8) | s_image_minor);

    static can_data_t data;     /* large: kept off the task's stack */

    while(esp_timer_get_time() < end_us)
    {
        vTaskDelay(pdMS_TO_TICKS(250));
        can_bus_get(&data);

        const can_node_t &node = data.node[NODE_AIR_DATA];

        if(can_fresh(&node.stamp, esp_timer_get_time(), CAN_PERIOD_HEARTBEAT_MS) &&
           node.state != 0 && node.firmware == expected)
            return true;
    }

    return false;
}

static void update_task(void *argument)
{
    (void)argument;

    char problem[sizeof(s_status.message)];
    const int64_t started_us = esp_timer_get_time();

    if(flash_image(problem, sizeof(problem)) != NULL)
    {
        rsu_update_status_t now;
        rsu_update_get_status(&now);

        can_bus_send_abandon();
        set_phase(RSU_UPDATE_FAILED, now.percent, "%s", problem);
    }
    else
    {
        const unsigned seconds =
            (unsigned)((esp_timer_get_time() - started_us) / 1000000);

        if(heard_new_application())
            set_phase(RSU_UPDATE_DONE, 100, "updated in %u s, running %u.%u",
                      seconds, s_image_major, s_image_minor);
        else
            set_phase(RSU_UPDATE_DONE, 100, "written and verified in %u s, "
                      "but no heartbeat from the new application yet - see the "
                      "CAN bus nodes", seconds);
    }

    free(s_image);
    s_image = NULL;

    portENTER_CRITICAL(&s_lock);
    s_busy = false;
    portEXIT_CRITICAL(&s_lock);

    vTaskDelete(NULL);
}

/* ---- interface ------------------------------------------------------------ */

const char *rsu_update_start(uint8_t *image, size_t length)
{
    char version[sizeof(s_status.image_version)];
    const char *problem = rsu_update_check(image, length, version,
                                                sizeof(version));

    if(problem != NULL)
    {
        free(image);
        return problem;
    }

    can_data_t *data = (can_data_t *)malloc(sizeof(can_data_t));

    if(data == NULL)
    {
        free(image);
        return "out of memory";
    }

    can_bus_get(data);
    const bool bus_up = data->bus.state == CAN_BUS_RUNNING ||
                        data->bus.state == CAN_BUS_ERROR_PASSIVE;
    free(data);

    if(!bus_up)
    {
        free(image);
        return "the CAN bus is not running";
    }

    portENTER_CRITICAL(&s_lock);
    const bool was_busy = s_busy;
    s_busy = true;
    portEXIT_CRITICAL(&s_lock);

    if(was_busy)
    {
        free(image);
        return "an update of the RSU is already running";
    }

    const uint8_t *h = image + HEADER_OFFSET;

    s_image = image;
    s_length = length;
    s_image_crc = get_u32(&h[12]);
    s_image_major = h[16];
    s_image_minor = h[17];

    portENTER_CRITICAL(&s_lock);
    s_status.image_bytes = (uint32_t)length;
    memcpy(s_status.image_version, version, sizeof(version));
    portEXIT_CRITICAL(&s_lock);

    set_phase(RSU_UPDATE_WAITING, 0, "starting, image %s, %u bytes",
              version, (unsigned)length);

    if(xTaskCreate(update_task, "rsu_update", TASK_STACK_BYTES, NULL,
                   TASK_PRIORITY, NULL) != pdPASS)
    {
        free(s_image);
        s_image = NULL;
        set_phase(RSU_UPDATE_FAILED, 0, "could not start the update task");

        portENTER_CRITICAL(&s_lock);
        s_busy = false;
        portEXIT_CRITICAL(&s_lock);

        return "could not start the update task";
    }

    return NULL;
}

bool rsu_update_busy(void)
{
    portENTER_CRITICAL(&s_lock);
    const bool busy = s_busy;
    portEXIT_CRITICAL(&s_lock);

    return busy;
}

void rsu_update_get_status(rsu_update_status_t *out)
{
    if(out == NULL)
        return;

    portENTER_CRITICAL(&s_lock);
    *out = s_status;
    portEXIT_CRITICAL(&s_lock);
}

const char *rsu_update_phase_name(rsu_update_phase_t phase)
{
    switch(phase)
    {
    case RSU_UPDATE_IDLE:      return "idle";
    case RSU_UPDATE_WAITING:   return "waiting";
    case RSU_UPDATE_ERASING:   return "erasing";
    case RSU_UPDATE_WRITING:   return "writing";
    case RSU_UPDATE_VERIFYING: return "verifying";
    case RSU_UPDATE_STARTING:  return "starting";
    case RSU_UPDATE_DONE:      return "done";
    case RSU_UPDATE_FAILED:    return "failed";
    }

    return "?";
}
