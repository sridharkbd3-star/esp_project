
#include "bmp280.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BMP280_ADDR_LOW          0x76
#define BMP280_ADDR_HIGH         0x77

#define BMP280_REG_CALIB         0x88
#define BMP280_REG_CHIP_ID       0xD0
#define BMP280_REG_RESET         0xE0
#define BMP280_REG_STATUS        0xF3
#define BMP280_REG_CTRL_MEAS     0xF4
#define BMP280_REG_CONFIG        0xF5
#define BMP280_REG_PRESS_MSB     0xF7

#define BMP280_CHIP_ID           0x58
#define BME280_CHIP_ID           0x60

#define BMP280_RESET_COMMAND     0xB6

#define BMP280_I2C_SPEED_HZ      100000
#define BMP280_I2C_TIMEOUT_MS    100

static const char *TAG = "BMP280";

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;

    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} bmp280_calibration_t;

static i2c_master_dev_handle_t s_device = NULL;
static bool s_initialized = false;
static uint8_t s_address = 0;
static bmp280_calibration_t s_calib;

/* ---------------------------------------------------------
 * I2C helpers
 * --------------------------------------------------------- */

static esp_err_t bmp280_read_registers(
    uint8_t reg,
    uint8_t *buffer,
    size_t length)
{
    if (s_device == NULL ||
        buffer == NULL ||
        length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        s_device,
        &reg,
        1,
        buffer,
        length,
        BMP280_I2C_TIMEOUT_MS
    );
}

static esp_err_t bmp280_write_register(
    uint8_t reg,
    uint8_t value)
{
    if (s_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t command[2] = {
        reg,
        value
    };

    return i2c_master_transmit(
        s_device,
        command,
        sizeof(command),
        BMP280_I2C_TIMEOUT_MS
    );
}

/* ---------------------------------------------------------
 * Little-endian calibration helpers
 * --------------------------------------------------------- */

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] |
           ((uint16_t)data[1] << 8);
}

static int16_t read_s16_le(const uint8_t *data)
{
    return (int16_t)read_u16_le(data);
}

/* ---------------------------------------------------------
 * Read factory calibration coefficients
 * --------------------------------------------------------- */

static esp_err_t bmp280_read_calibration(void)
{
    uint8_t buffer[24];

    esp_err_t err = bmp280_read_registers(
        BMP280_REG_CALIB,
        buffer,
        sizeof(buffer)
    );

    if (err != ESP_OK) {
        return err;
    }

    s_calib.dig_T1 = read_u16_le(&buffer[0]);
    s_calib.dig_T2 = read_s16_le(&buffer[2]);
    s_calib.dig_T3 = read_s16_le(&buffer[4]);

    s_calib.dig_P1 = read_u16_le(&buffer[6]);
    s_calib.dig_P2 = read_s16_le(&buffer[8]);
    s_calib.dig_P3 = read_s16_le(&buffer[10]);
    s_calib.dig_P4 = read_s16_le(&buffer[12]);
    s_calib.dig_P5 = read_s16_le(&buffer[14]);
    s_calib.dig_P6 = read_s16_le(&buffer[16]);
    s_calib.dig_P7 = read_s16_le(&buffer[18]);
    s_calib.dig_P8 = read_s16_le(&buffer[20]);
    s_calib.dig_P9 = read_s16_le(&buffer[22]);

    /*
     * dig_P1 must not be zero.
     * It is used as a divisor in pressure compensation.
     */
    if (s_calib.dig_P1 == 0) {
        ESP_LOGE(TAG, "Invalid pressure calibration");
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Temperature compensation
 *
 * Based on Bosch BMP280 compensation equations.
 * Returns temperature in degrees Celsius.
 * Also produces t_fine for pressure compensation.
 * --------------------------------------------------------- */

static float bmp280_compensate_temperature(
    int32_t adc_T,
    int32_t *t_fine)
{
    int32_t var1;
    int32_t var2;

    var1 = ((((adc_T >> 3) -
              ((int32_t)s_calib.dig_T1 << 1))) *
            ((int32_t)s_calib.dig_T2)) >> 11;

    var2 = (((((adc_T >> 4) -
               ((int32_t)s_calib.dig_T1)) *
              ((adc_T >> 4) -
               ((int32_t)s_calib.dig_T1))) >> 12) *
            ((int32_t)s_calib.dig_T3)) >> 14;

    *t_fine = var1 + var2;

    int32_t temperature =
        (*t_fine * 5 + 128) >> 8;

    return temperature / 100.0f;
}

/* ---------------------------------------------------------
 * Pressure compensation
 *
 * Uses Bosch's 64-bit integer algorithm.
 * Returns pressure in hPa.
 * --------------------------------------------------------- */

static float bmp280_compensate_pressure(
    int32_t adc_P,
    int32_t t_fine)
{
    int64_t var1;
    int64_t var2;
    int64_t pressure;

    var1 = ((int64_t)t_fine) - 128000;

    var2 = var1 * var1 *
           (int64_t)s_calib.dig_P6;

    var2 = var2 +
           ((var1 *
             (int64_t)s_calib.dig_P5) << 17);

    var2 = var2 +
           (((int64_t)s_calib.dig_P4) << 35);

    var1 = ((var1 * var1 *
             (int64_t)s_calib.dig_P3) >> 8) +
           ((var1 *
             (int64_t)s_calib.dig_P2) << 12);

    var1 = (((((int64_t)1) << 47) + var1) *
            (int64_t)s_calib.dig_P1) >> 33;

    if (var1 == 0) {
        return 0.0f;
    }

    pressure = 1048576 - adc_P;

    pressure =
        (((pressure << 31) - var2) * 3125) /
        var1;

    var1 = ((int64_t)s_calib.dig_P9 *
            (pressure >> 13) *
            (pressure >> 13)) >> 25;

    var2 = ((int64_t)s_calib.dig_P8 *
            pressure) >> 19;

    pressure =
        ((pressure + var1 + var2) >> 8) +
        (((int64_t)s_calib.dig_P7) << 4);

    /*
     * Bosch algorithm returns pressure
     * in Pa multiplied by 256.
     *
     * Convert to hPa:
     * pressure / (256 * 100).
     */
    return (float)pressure / 25600.0f;
}

/* ---------------------------------------------------------
 * Initialize BMP280
 * --------------------------------------------------------- */

esp_err_t bmp280_init(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_OK;
    }

    /*
     * If a previous initialization failed after
     * registering a device, clean up first.
     */
    if (s_device != NULL) {
        i2c_master_bus_rm_device(s_device);
        s_device = NULL;
    }

    s_address = 0;
    memset(&s_calib, 0, sizeof(s_calib));

    ESP_LOGI(TAG, "Searching for BMP280/BME280");

    const uint8_t addresses[] = {
        BMP280_ADDR_LOW,
        BMP280_ADDR_HIGH
    };

    uint8_t chip_id = 0;
    esp_err_t err = ESP_ERR_NOT_FOUND;

    for (size_t i = 0;
         i < sizeof(addresses);
         i++) {

        uint8_t address = addresses[i];

        err = i2c_master_probe(
            bus,
            address,
            BMP280_I2C_TIMEOUT_MS
        );

        if (err != ESP_OK) {
            continue;
        }

        i2c_device_config_t dev_config = {
            .dev_addr_length =
                I2C_ADDR_BIT_LEN_7,

            .device_address = address,

            .scl_speed_hz =
                BMP280_I2C_SPEED_HZ
        };

        err = i2c_master_bus_add_device(
            bus,
            &dev_config,
            &s_device
        );

        if (err != ESP_OK) {
            return err;
        }

        err = bmp280_read_registers(
            BMP280_REG_CHIP_ID,
            &chip_id,
            1
        );

        if (err == ESP_OK &&
            (chip_id == BMP280_CHIP_ID ||
             chip_id == BME280_CHIP_ID)) {

            s_address = address;
            break;
        }

        ESP_LOGW(
            TAG,
            "Unexpected chip ID at 0x%02X: 0x%02X",
            address,
            chip_id
        );

        i2c_master_bus_rm_device(s_device);
        s_device = NULL;
    }

    if (s_device == NULL) {
        ESP_LOGW(TAG, "BMP280/BME280 not detected");
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(
        TAG,
        "Sensor found at 0x%02X, chip ID 0x%02X",
        s_address,
        chip_id
    );

    /* Reset the sensor */

    err = bmp280_write_register(
        BMP280_REG_RESET,
        BMP280_RESET_COMMAND
    );

    if (err != ESP_OK) {
        goto init_failed;
    }

    vTaskDelay(pdMS_TO_TICKS(10));

    /* Wait until calibration copying is complete */

    bool ready = false;

    for (int attempt = 0; attempt < 20; attempt++) {

        uint8_t status = 0;

        err = bmp280_read_registers(
            BMP280_REG_STATUS,
            &status,
            1
        );

        if (err != ESP_OK) {
            goto init_failed;
        }

        if ((status & 0x01) == 0) {
            ready = true;
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (!ready) {
        err = ESP_ERR_TIMEOUT;
        goto init_failed;
    }

    /* Read calibration data */

    err = bmp280_read_calibration();

    if (err != ESP_OK) {
        goto init_failed;
    }

    /*
     * Configure standby time and filtering:
     *
     * standby = 500 ms
     * filter  = coefficient 4
     *
     * config = 0x90
     */
    err = bmp280_write_register(
        BMP280_REG_CONFIG,
        0x90
    );

    if (err != ESP_OK) {
        goto init_failed;
    }

    /*
     * Configure measurements:
     *
     * Temperature oversampling x2
     * Pressure oversampling x4
     * Normal measurement mode
     *
     * ctrl_meas = 0x4F
     */
    err = bmp280_write_register(
        BMP280_REG_CTRL_MEAS,
        0x4F
    );

    if (err != ESP_OK) {
        goto init_failed;
    }

    s_initialized = true;

    ESP_LOGI(
        TAG,
        "BMP280 temperature/pressure initialized"
    );

    return ESP_OK;

init_failed:

    ESP_LOGE(
        TAG,
        "Initialization failed: %s",
        esp_err_to_name(err)
    );

    i2c_master_bus_rm_device(s_device);
    s_device = NULL;
    s_address = 0;
    s_initialized = false;

    return err;
}

/* ---------------------------------------------------------
 * Read temperature and pressure
 * --------------------------------------------------------- */

esp_err_t bmp280_read(bmp280_data_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_initialized || s_device == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t raw[6];

    esp_err_t err = bmp280_read_registers(
        BMP280_REG_PRESS_MSB,
        raw,
        sizeof(raw)
    );

    if (err != ESP_OK) {
        ESP_LOGW(
            TAG,
            "Sensor read failed: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    /*
     * Pressure and temperature are each
     * stored as unsigned 20-bit ADC values.
     */
    int32_t adc_P =
        ((int32_t)raw[0] << 12) |
        ((int32_t)raw[1] << 4) |
        ((int32_t)raw[2] >> 4);

    int32_t adc_T =
        ((int32_t)raw[3] << 12) |
        ((int32_t)raw[4] << 4) |
        ((int32_t)raw[5] >> 4);

    /*
     * 0x80000 indicates a skipped or
     * unavailable measurement.
     */
    if (adc_P == 0x80000 ||
        adc_T == 0x80000) {

        return ESP_ERR_INVALID_RESPONSE;
    }

    int32_t t_fine = 0;

    data->temperature_c =
        bmp280_compensate_temperature(
            adc_T,
            &t_fine
        );

    data->pressure_hpa =
        bmp280_compensate_pressure(
            adc_P,
            t_fine
        );

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Initialization status
 * --------------------------------------------------------- */

bool bmp280_is_initialized(void)
{
    return s_initialized;
}
