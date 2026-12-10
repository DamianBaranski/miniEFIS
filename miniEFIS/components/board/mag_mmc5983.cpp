#include "mag.h"
#include "board_i2c.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/*
 * MEMSIC MMC5983MA, over I2C. Built instead of the QMC5883 driver when
 * CONFIG_MAG_MMC5983MA is set (components/board/Kconfig).
 *
 * Range +-8 G, 18 bit, 16384 counts a gauss with zero field at 2^17.
 * The control registers are write only: they read back as zero.
 */

static const char *TAG = "mag";

static const uint8_t REG_DATA = 0x00;       /* 0x00..0x06, see mag_read() */
static const uint8_t REG_STATUS = 0x08;
static const uint8_t REG_CONTROL_0 = 0x09;
static const uint8_t REG_CONTROL_1 = 0x0A;
static const uint8_t REG_CONTROL_2 = 0x0B;
static const uint8_t REG_PRODUCT_ID = 0x2F;

static const uint8_t PRODUCT_ID = 0x30;

/* CONTROL_0 */
static const uint8_t SET = 0x08;            /* one SET pulse */
static const uint8_t AUTO_SR_EN = 0x20;     /* periodic SET in continuous mode */

/* CONTROL_1: bandwidth 100 Hz (an 8 ms measurement), every axis on. */
static const uint8_t SW_RST = 0x80;
static const uint8_t CONTROL_1 = 0x00;

/*
 * CONTROL_2: continuous at 50 Hz, with a SET pulse every 100
 * measurements (2 s) to clear any magnetisation a strong field left in
 * the sensor:
 *   EN_PRD_SET[7]=1 PRD_SET[6:4]=011 CMM_EN[3]=1 CM_FREQ[2:0]=100.
 * A pulse on every measurement would cost noise and current for
 * nothing; the bridge offset the pulses would cancel is a constant the
 * calibration's hard iron offset takes out anyway.
 */
static const uint8_t CONTROL_2 = 0xBC;

static const int32_t NULL_FIELD = 131072;               /* 2^17 */
static const int32_t FULL_SCALE = 262143;               /* 2^18 - 1 */
static const float COUNTS_PER_GAUSS = 16384.0f;
static const float MICROTESLA_PER_GAUSS = 100.0f;

static i2c_master_dev_handle_t s_device = NULL;
static bool s_present = false;

static esp_err_t configure(void)
{
    uint8_t id = 0;

    esp_err_t err = board_i2c_read_byte(s_device, REG_PRODUCT_ID, &id);

    if(err != ESP_OK)
        return err;

    if(id != PRODUCT_ID)
    {
        ESP_LOGE(TAG, "0x%02x answered but reports product id 0x%02x, "
                      "expected 0x%02x (MMC5983MA)",
                 MAG_ADDR_MMC5983MA, id, PRODUCT_ID);
        return ESP_ERR_NOT_SUPPORTED;
    }

    err = board_i2c_write_byte(s_device, REG_CONTROL_1, SW_RST);

    if(err != ESP_OK)
        return err;

    /* 10 ms to come back from a reset. */
    vTaskDelay(pdMS_TO_TICKS(15));

    /* Start from a known magnetisation rather than wait for the first
     * periodic pulse. */
    err = board_i2c_write_byte(s_device, REG_CONTROL_0, SET);

    if(err != ESP_OK)
        return err;

    vTaskDelay(pdMS_TO_TICKS(2));

    err = board_i2c_write_byte(s_device, REG_CONTROL_1, CONTROL_1);

    if(err != ESP_OK)
        return err;

    err = board_i2c_write_byte(s_device, REG_CONTROL_0, AUTO_SR_EN);

    if(err != ESP_OK)
        return err;

    /* CONTROL_2 last: it starts the conversions. */
    return board_i2c_write_byte(s_device, REG_CONTROL_2, CONTROL_2);
}

esp_err_t mag_init(void)
{
    s_present = false;

    if(board_i2c_probe(MAG_ADDR_MMC5983MA) != ESP_OK)
    {
        ESP_LOGI(TAG, "no magnetometer at 0x%02x", MAG_ADDR_MMC5983MA);
        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t err = board_i2c_add_device(MAG_ADDR_MMC5983MA, &s_device);

    if(err != ESP_OK)
        return err;

    err = configure();

    if(err != ESP_OK)
        return err;

    s_present = true;

    ESP_LOGI(TAG, "%s at 0x%02x", mag_chip_name(), MAG_ADDR_MMC5983MA);

    return ESP_OK;
}

bool mag_present(void)
{
    return s_present;
}

mag_chip_t mag_chip(void)
{
    return s_present ? MAG_CHIP_MMC5983MA : MAG_CHIP_NONE;
}

const char *mag_chip_name(void)
{
    return s_present ? "MMC5983MA" : "none";
}

uint8_t mag_address(void)
{
    return s_present ? MAG_ADDR_MMC5983MA : 0;
}

esp_err_t mag_read(mag_sample_t *sample)
{
    if(sample == NULL)
        return ESP_ERR_INVALID_ARG;

    if(!s_present)
        return ESP_ERR_INVALID_STATE;

    /*
     * Data through status in one burst, as the IMU task can spare one
     * transfer and no more:
     *
     *   0x00 0x01  x[17:10] x[9:2]
     *   0x02 0x03  y[17:10] y[9:2]
     *   0x04 0x05  z[17:10] z[9:2]
     *   0x06       x[1:0] y[1:0] z[1:0] in bits 7:6, 5:4, 3:2
     *   0x07       temperature, unused
     *   0x08       status
     */
    uint8_t raw[REG_STATUS - REG_DATA + 1];

    const esp_err_t err = board_i2c_read(s_device, REG_DATA, raw, sizeof(raw));

    if(err != ESP_OK)
        return err;

    const float scale = MICROTESLA_PER_GAUSS / COUNTS_PER_GAUSS;
    bool overflow = false;

    for(int axis = 0; axis < 3; axis++)
    {
        const int32_t counts = (int32_t)raw[axis * 2] << 10 |
                               (int32_t)raw[axis * 2 + 1] << 2 |
                               ((raw[6] >> (6 - axis * 2)) & 0x03);

        /* No overflow flag on this part: a reading pinned at either end
         * of the range is one. */
        if(counts == 0 || counts == FULL_SCALE)
            overflow = true;

        sample->raw[axis] = counts - NULL_FIELD;
    }

    sample->x_uT = (float)sample->raw[0] * scale;
    sample->y_uT = (float)sample->raw[1] * scale;
    sample->z_uT = (float)sample->raw[2] * scale;
    sample->overflow = overflow;

    return ESP_OK;
}
