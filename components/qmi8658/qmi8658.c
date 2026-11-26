
#include "qmi8658.h"

#include <stdint.h>
#include <stddef.h>
#include "esp_log.h"

#define QMI8658_ADDRESS        0x6B

#define QMI_REG_WHO_AM_I       0x00
#define QMI_REG_CTRL1          0x02
#define QMI_REG_CTRL2          0x03
#define QMI_REG_CTRL3          0x04
#define QMI_REG_CTRL7          0x08

#define QMI_REG_ACCEL_X_L      0x35
#define QMI_REG_GYRO_X_L       0x3B

/* Accelerometer +/-2g */
#define ACCEL_COUNTS_PER_G     16384.0f

/* Gyroscope +/-512 degrees/second */
#define GYRO_COUNTS_PER_DPS    64.0f

static const char *TAG = "QMI8658";
static i2c_master_dev_handle_t qmi_dev = NULL;

static esp_err_t read_registers(
    uint8_t reg,
    uint8_t *data,
    size_t length)
{
    if (qmi_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    return i2c_master_transmit_receive(
        qmi_dev, &reg, 1, data, length, 100);
}

static esp_err_t write_register(
    uint8_t reg,
    uint8_t value)
{
    if (qmi_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buffer[2] = {reg, value};

    return i2c_master_transmit(
        qmi_dev, buffer, sizeof(buffer), 100);
}

esp_err_t qmi8658_init(
    i2c_master_bus_handle_t bus_handle)
{
    if (bus_handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = QMI8658_ADDRESS,
        .scl_speed_hz = 400000,
    };

    esp_err_t err = i2c_master_bus_add_device(
        bus_handle, &config, &qmi_dev);

    if (err != ESP_OK) {
        return err;
    }

    uint8_t chip_id = 0;

    err = read_registers(
        QMI_REG_WHO_AM_I, &chip_id, 1);

    if (err != ESP_OK) {
        return err;
    }

    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X", chip_id);

    if (chip_id != 0x05) {
        return ESP_FAIL;
    }

    /* Enable register address auto-increment */
    err = write_register(QMI_REG_CTRL1, 0x40);
    if (err != ESP_OK) return err;

    /* Accelerometer: +/-2g */
    err = write_register(QMI_REG_CTRL2, 0x03);
    if (err != ESP_OK) return err;

    /* Gyroscope: +/-512 dps */
    err = write_register(QMI_REG_CTRL3, 0x53);
    if (err != ESP_OK) return err;

    /* Enable accelerometer and gyroscope */
    err = write_register(QMI_REG_CTRL7, 0x03);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "Accelerometer and gyroscope enabled");
    return ESP_OK;
}

static esp_err_t read_xyz(
    uint8_t start_reg,
    float scale,
    AccelData_t *data)
{
    if (data == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t raw[6];

    esp_err_t err = read_registers(
        start_reg, raw, sizeof(raw));

    if (err != ESP_OK) {
        return err;
    }

    int16_t x = (int16_t)(
        ((uint16_t)raw[1] << 8) | raw[0]);

    int16_t y = (int16_t)(
        ((uint16_t)raw[3] << 8) | raw[2]);

    int16_t z = (int16_t)(
        ((uint16_t)raw[5] << 8) | raw[4]);

    data->x = (float)x / scale;
    data->y = (float)y / scale;
    data->z = (float)z / scale;

    return ESP_OK;
}

esp_err_t qmi8658_read_accel(AccelData_t *accel)
{
    return read_xyz(
        QMI_REG_ACCEL_X_L,
        ACCEL_COUNTS_PER_G,
        accel);
}

esp_err_t qmi8658_read_gyro(AccelData_t *gyro)
{
    return read_xyz(
        QMI_REG_GYRO_X_L,
        GYRO_COUNTS_PER_DPS,
        gyro);
}
