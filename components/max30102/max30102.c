
#include "max30102.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define MAX_I2C_ADDRESS       0x57
#define MAX_I2C_SPEED_HZ      100000
#define MAX_I2C_TIMEOUT_MS    100

#define MAX_PART_ID_REG       0xFF

/* MAX30100 registers */
#define M100_FIFO_WR_PTR      0x02
#define M100_OVF_COUNTER      0x03
#define M100_FIFO_RD_PTR      0x04
#define M100_FIFO_DATA        0x05
#define M100_MODE_CONFIG      0x06
#define M100_SPO2_CONFIG      0x07
#define M100_LED_CONFIG       0x09

/* MAX30102 registers */
#define M102_FIFO_WR_PTR      0x04
#define M102_OVF_COUNTER      0x05
#define M102_FIFO_RD_PTR      0x06
#define M102_FIFO_DATA        0x07
#define M102_FIFO_CONFIG      0x08
#define M102_MODE_CONFIG      0x09
#define M102_SPO2_CONFIG      0x0A
#define M102_LED1_PA          0x0C
#define M102_LED2_PA          0x0D

#define MAX_FIFO_CAPACITY     16
#define MAX102_FIFO_CAPACITY  32

static const char *TAG = "MAX_SENSOR";

static i2c_master_dev_handle_t s_dev = NULL;
static bool s_initialized = false;

static max_sensor_type_t s_type =
    MAX_SENSOR_UNKNOWN;

static uint32_t s_overflows = 0;

/* --------------------------------------------------
 * I2C register helpers
 * -------------------------------------------------- */

static esp_err_t write_reg(
    uint8_t reg,
    uint8_t value)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t data[2] = {
        reg,
        value
    };

    return i2c_master_transmit(
        s_dev,
        data,
        sizeof(data),
        MAX_I2C_TIMEOUT_MS
    );
}

static esp_err_t read_regs(
    uint8_t reg,
    uint8_t *buffer,
    size_t length)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (buffer == NULL || length == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    return i2c_master_transmit_receive(
        s_dev,
        &reg,
        1,
        buffer,
        length,
        MAX_I2C_TIMEOUT_MS
    );
}

static esp_err_t read_reg(
    uint8_t reg,
    uint8_t *value)
{
    return read_regs(reg, value, 1);
}

/* --------------------------------------------------
 * Sensor-specific register selection
 * -------------------------------------------------- */

static uint8_t reg_wr_ptr(void)
{
    return s_type == MAX_SENSOR_30100
        ? M100_FIFO_WR_PTR
        : M102_FIFO_WR_PTR;
}

static uint8_t reg_ovf(void)
{
    return s_type == MAX_SENSOR_30100
        ? M100_OVF_COUNTER
        : M102_OVF_COUNTER;
}

static uint8_t reg_rd_ptr(void)
{
    return s_type == MAX_SENSOR_30100
        ? M100_FIFO_RD_PTR
        : M102_FIFO_RD_PTR;
}

static uint8_t reg_fifo_data(void)
{
    return s_type == MAX_SENSOR_30100
        ? M100_FIFO_DATA
        : M102_FIFO_DATA;
}

static uint8_t reg_mode(void)
{
    return s_type == MAX_SENSOR_30100
        ? M100_MODE_CONFIG
        : M102_MODE_CONFIG;
}

static uint8_t fifo_mask(void)
{
    return s_type == MAX_SENSOR_30100
        ? 0x0F
        : 0x1F;
}

static size_t fifo_capacity(void)
{
    return s_type == MAX_SENSOR_30100
        ? MAX_FIFO_CAPACITY
        : MAX102_FIFO_CAPACITY;
}

/* --------------------------------------------------
 * Reset FIFO
 * -------------------------------------------------- */

static esp_err_t reset_fifo(void)
{
    esp_err_t err;

    err = write_reg(reg_wr_ptr(), 0);

    if (err != ESP_OK) {
        return err;
    }

    err = write_reg(reg_ovf(), 0);

    if (err != ESP_OK) {
        return err;
    }

    return write_reg(reg_rd_ptr(), 0);
}

/* --------------------------------------------------
 * Reset sensor and wait for completion
 * -------------------------------------------------- */

static esp_err_t reset_sensor(void)
{
    esp_err_t err = write_reg(
        reg_mode(),
        0x40
    );

    if (err != ESP_OK) {
        return err;
    }

    for (int i = 0; i < 50; i++) {

        uint8_t mode = 0;

        vTaskDelay(pdMS_TO_TICKS(2));

        err = read_reg(
            reg_mode(),
            &mode
        );

        if (err != ESP_OK) {
            return err;
        }

        if ((mode & 0x40) == 0) {
            return ESP_OK;
        }
    }

    return ESP_ERR_TIMEOUT;
}

/* --------------------------------------------------
 * Configure MAX30100
 * -------------------------------------------------- */

static esp_err_t configure_max30100(void)
{
    esp_err_t err;

    /*
     * MAX30100 SpO2 configuration:
     * 0x47:
     * - High-resolution mode
     * - 100 samples per second
     * - 1600 us LED pulse width
     */
    err = write_reg(
        M100_SPO2_CONFIG,
        0x47
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * LED current configuration.
     * 0x77 sets both LED current fields
     * to a moderate operating level.
     */
    err = write_reg(
        M100_LED_CONFIG,
        0x77
    );

    if (err != ESP_OK) {
        return err;
    }

    err = reset_fifo();

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Mode 0x03:
     * RED + IR SpO2 measurement mode.
     */
    return write_reg(
        M100_MODE_CONFIG,
        0x03
    );
}

/* --------------------------------------------------
 * Configure MAX30102
 * -------------------------------------------------- */

static esp_err_t configure_max30102(void)
{
    esp_err_t err;

    /* Disable interrupts; use polling */
    err = write_reg(0x02, 0x00);

    if (err != ESP_OK) {
        return err;
    }

    err = write_reg(0x03, 0x00);

    if (err != ESP_OK) {
        return err;
    }

    /*
     * FIFO averaging: 4 samples.
     * FIFO rollover enabled.
     */
    err = write_reg(
        M102_FIFO_CONFIG,
        0x5F
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * 100 SPS, 18-bit resolution.
     */
    err = write_reg(
        M102_SPO2_CONFIG,
        0x27
    );

    if (err != ESP_OK) {
        return err;
    }

    err = write_reg(
        M102_LED1_PA,
        0x24
    );

    if (err != ESP_OK) {
        return err;
    }

    err = write_reg(
        M102_LED2_PA,
        0x24
    );

    if (err != ESP_OK) {
        return err;
    }

    err = reset_fifo();

    if (err != ESP_OK) {
        return err;
    }

    return write_reg(
        M102_MODE_CONFIG,
        0x03
    );
}

/* --------------------------------------------------
 * Public initialization
 * -------------------------------------------------- */

esp_err_t max30102_init(
    i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_initialized) {
        return ESP_OK;
    }

    s_type = MAX_SENSOR_UNKNOWN;
    s_overflows = 0;

    if (s_dev != NULL) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }

    esp_err_t err = i2c_master_probe(
        bus,
        MAX_I2C_ADDRESS,
        MAX_I2C_TIMEOUT_MS
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "No sensor at address 0x57"
        );
        return err;
    }

    i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MAX_I2C_ADDRESS,
        .scl_speed_hz = MAX_I2C_SPEED_HZ
    };

    err = i2c_master_bus_add_device(
        bus,
        &config,
        &s_dev
    );

    if (err != ESP_OK) {
        return err;
    }

    uint8_t part_id = 0;

    err = read_reg(
        MAX_PART_ID_REG,
        &part_id
    );

    if (err != ESP_OK) {
        goto failed;
    }

    ESP_LOGI(
        TAG,
        "Detected part ID: 0x%02X",
        part_id
    );

    if (part_id == 0x11) {

        s_type = MAX_SENSOR_30100;

        ESP_LOGI(
            TAG,
            "Sensor identified as MAX30100"
        );

    } else if (part_id == 0x15) {

        s_type = MAX_SENSOR_30102;

        ESP_LOGI(
            TAG,
            "Sensor identified as MAX30102-compatible"
        );

    } else {

        ESP_LOGE(
            TAG,
            "Unsupported part ID: 0x%02X",
            part_id
        );

        err = ESP_ERR_NOT_SUPPORTED;
        goto failed;
    }

    err = reset_sensor();

    if (err != ESP_OK) {
        goto failed;
    }

    if (s_type == MAX_SENSOR_30100) {
        err = configure_max30100();
    } else {
        err = configure_max30102();
    }

    if (err != ESP_OK) {
        goto failed;
    }

    s_initialized = true;

    ESP_LOGI(
        TAG,
        "Optical sensor initialized successfully"
    );

    return ESP_OK;

failed:

    ESP_LOGE(
        TAG,
        "Initialization failed: %s",
        esp_err_to_name(err)
    );

    if (s_dev != NULL) {
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }

    s_type = MAX_SENSOR_UNKNOWN;
    s_initialized = false;

    return err;
}

/* --------------------------------------------------
 * FIFO reading for both sensor models
 * -------------------------------------------------- */

esp_err_t max30102_read_fifo(
    max30102_sample_t *samples,
    size_t max_samples,
    size_t *count)
{
    if (samples == NULL ||
        count == NULL ||
        max_samples == 0) {

        return ESP_ERR_INVALID_ARG;
    }

    *count = 0;

    if (!s_initialized ||
        s_dev == NULL) {

        return ESP_ERR_INVALID_STATE;
    }

    uint8_t pointers[3] = {0};

    /*
     * Both devices arrange FIFO write pointer,
     * overflow counter and read pointer in
     * three consecutive registers, but the
     * starting address differs.
     */
    esp_err_t err = read_regs(
        reg_wr_ptr(),
        pointers,
        sizeof(pointers)
    );

    if (err != ESP_OK) {
        return err;
    }

    uint8_t mask = fifo_mask();

    uint8_t wr = pointers[0] & mask;
    uint8_t ovf = pointers[1] & mask;
    uint8_t rd = pointers[2] & mask;

    if (ovf != 0) {

        s_overflows++;

        ESP_LOGW(
            TAG,
            "FIFO overflow detected: %u",
            (unsigned)ovf
        );

        return reset_fifo();
    }

    size_t available =
        (wr - rd) & mask;

    if (available == 0) {
        return ESP_OK;
    }

    if (available > max_samples) {
        available = max_samples;
    }

    if (available > fifo_capacity()) {
        available = fifo_capacity();
    }

    /*
     * MAX30100: 4 bytes per sample
     * MAX30102: 6 bytes per sample
     */
    size_t bytes_per_sample =
        s_type == MAX_SENSOR_30100 ? 4 : 6;

    uint8_t raw[
        MAX102_FIFO_CAPACITY * 6
    ];

    err = read_regs(
        reg_fifo_data(),
        raw,
        available * bytes_per_sample
    );

    if (err != ESP_OK) {
        return err;
    }

    for (size_t i = 0; i < available; i++) {

        const uint8_t *p =
            &raw[i * bytes_per_sample];

        if (s_type == MAX_SENSOR_30100) {

            /*
             * MAX30100 FIFO order:
             * IR high, IR low,
             * RED high, RED low.
             */
            samples[i].ir =
                ((uint32_t)p[0] << 8) |
                (uint32_t)p[1];

            samples[i].red =
                ((uint32_t)p[2] << 8) |
                (uint32_t)p[3];

        } else {

            /*
             * MAX30102 FIFO order:
             * RED: 3 bytes
             * IR:  3 bytes
             */
            samples[i].red =
                (((uint32_t)p[0] << 16) |
                 ((uint32_t)p[1] << 8) |
                 (uint32_t)p[2]) & 0x3FFFF;

            samples[i].ir =
                (((uint32_t)p[3] << 16) |
                 ((uint32_t)p[4] << 8) |
                 (uint32_t)p[5]) & 0x3FFFF;
        }
    }

    *count = available;

    return ESP_OK;
}

/* --------------------------------------------------
 * Read one sample
 * -------------------------------------------------- */

esp_err_t max30102_read(
    max30102_sample_t *sample)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t count = 0;

    esp_err_t err = max30102_read_fifo(
        sample,
        1,
        &count
    );

    if (err != ESP_OK) {
        return err;
    }

    if (count == 0) {
        return ESP_ERR_NOT_FOUND;
    }

    return ESP_OK;
}

/* --------------------------------------------------
 * Status and diagnostics
 * -------------------------------------------------- */

uint32_t max30102_get_overflow_count(void)
{
    return s_overflows;
}

bool max30102_is_initialized(void)
{
    return s_initialized;
}

max_sensor_type_t max30102_get_sensor_type(void)
{
    return s_type;
}
