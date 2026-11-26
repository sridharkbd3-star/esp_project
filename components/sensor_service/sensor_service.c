
#include "sensor_service.h"

#include <string.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "qmi8658.h"
#include "bmp280.h"
#include "max30102.h"

/* Sampling intervals */

#define SENSOR_TASK_STACK_SIZE  6144
#define SENSOR_TASK_PRIORITY    5
#define SENSOR_TASK_PERIOD_MS   10

#define QMI_UPDATE_MS           100
#define BMP_UPDATE_MS           500
#define MAX_UPDATE_MS           20

#define MAX_FIFO_BATCH_SIZE     32

static const char *TAG = "SENSOR_SERVICE";

static QueueHandle_t s_snapshot_queue = NULL;

static bool s_service_started = false;

static bool s_qmi_ready = false;
static bool s_bmp_ready = false;
static bool s_max_ready = false;

/* Get elapsed milliseconds */

static uint32_t sensor_now_ms(void)
{
    return (uint32_t)(
        esp_timer_get_time() / 1000ULL
    );
}

/* Publish a complete sensor snapshot */

static void sensor_publish(
    const sensor_snapshot_t *snapshot)
{
    if (s_snapshot_queue != NULL) {
        xQueueOverwrite(
            s_snapshot_queue,
            snapshot
        );
    }
}

/* Continuous sensor sampling task */

static void sensor_task(void *arg)
{
    (void)arg;

    sensor_snapshot_t snapshot = {0};

    snapshot.qmi_status = s_qmi_ready
        ? SENSOR_STATUS_ERROR
        : SENSOR_STATUS_NOT_INITIALIZED;

    snapshot.bmp_status = s_bmp_ready
        ? SENSOR_STATUS_ERROR
        : SENSOR_STATUS_NOT_INITIALIZED;

    snapshot.max_status = s_max_ready
        ? SENSOR_STATUS_ERROR
        : SENSOR_STATUS_NOT_INITIALIZED;

    uint32_t last_qmi_ms = 0;
    uint32_t last_bmp_ms = 0;
    uint32_t last_max_ms = 0;

    max30102_sample_t max_samples[
        MAX_FIFO_BATCH_SIZE
    ];

    ESP_LOGI(TAG, "Sensor task started");

    sensor_publish(&snapshot);

    while (1) {

        uint32_t now = sensor_now_ms();

        /* =========================================
         * QMI8658: Accelerometer and gyroscope
         * ========================================= */

        if (s_qmi_ready &&
            (uint32_t)(now - last_qmi_ms) >=
                QMI_UPDATE_MS) {

            last_qmi_ms = now;

            AccelData_t accel_data = {0};
            AccelData_t gyro_data = {0};

            /*
             * These are the actual functions
             * provided by your QMI8658 driver.
             */
            esp_err_t accel_err =
                qmi8658_read_accel(&accel_data);

            esp_err_t gyro_err =
                qmi8658_read_gyro(&gyro_data);

            if (accel_err == ESP_OK &&
                gyro_err == ESP_OK) {

                snapshot.qmi.accel.x =
                    accel_data.x;

                snapshot.qmi.accel.y =
                    accel_data.y;

                snapshot.qmi.accel.z =
                    accel_data.z;

                snapshot.qmi.gyro.x =
                    gyro_data.x;

                snapshot.qmi.gyro.y =
                    gyro_data.y;

                snapshot.qmi.gyro.z =
                    gyro_data.z;

                snapshot.qmi_status =
                    SENSOR_STATUS_OK;

                snapshot.qmi_update_ms = now;

            } else {

                snapshot.qmi_status =
                    SENSOR_STATUS_ERROR;

                ESP_LOGW(
                    TAG,
                    "QMI read failed: accel=%s gyro=%s",
                    esp_err_to_name(accel_err),
                    esp_err_to_name(gyro_err)
                );
            }
        }

        /* =========================================
         * BMP280: Temperature and pressure
         * ========================================= */

        if (s_bmp_ready &&
            (uint32_t)(now - last_bmp_ms) >=
                BMP_UPDATE_MS) {

            last_bmp_ms = now;

            bmp280_data_t bmp_data = {0};

            esp_err_t err =
                bmp280_read(&bmp_data);

            if (err == ESP_OK) {

                snapshot.bmp.temperature_c =
                    bmp_data.temperature_c;

                snapshot.bmp.pressure_hpa =
                    bmp_data.pressure_hpa;

                snapshot.bmp_status =
                    SENSOR_STATUS_OK;

                snapshot.bmp_update_ms = now;

            } else {

                snapshot.bmp_status =
                    SENSOR_STATUS_ERROR;

                ESP_LOGW(
                    TAG,
                    "BMP read failed: %s",
                    esp_err_to_name(err)
                );
            }
        }

        /* =========================================
         * MAX30102: RED and IR FIFO readings
         * ========================================= */

        if (s_max_ready &&
            (uint32_t)(now - last_max_ms) >=
                MAX_UPDATE_MS) {

            last_max_ms = now;

            size_t count = 0;

            esp_err_t err =
                max30102_read_fifo(
                    max_samples,
                    MAX_FIFO_BATCH_SIZE,
                    &count
                );

            /*
             * The driver maintains a cumulative
             * count of detected FIFO overflows.
             */
            snapshot.max_fifo_overflow_count =
                max30102_get_overflow_count();

            if (err == ESP_OK) {

                if (count > 0) {

                    const max30102_sample_t *latest =
                        &max_samples[count - 1];

                    snapshot.max.red =
                        latest->red;

                    snapshot.max.ir =
                        latest->ir;

                    snapshot.max_status =
                        SENSOR_STATUS_OK;

                    snapshot.max_update_ms = now;
                }

            } else {

                snapshot.max_status =
                    SENSOR_STATUS_ERROR;

                ESP_LOGW(
                    TAG,
                    "MAX FIFO read failed: %s",
                    esp_err_to_name(err)
                );
            }
        }

        /* Publish latest complete snapshot */

        sensor_publish(&snapshot);

        vTaskDelay(
            pdMS_TO_TICKS(
                SENSOR_TASK_PERIOD_MS
            )
        );
    }
}

/* Initialize the three sensors */

esp_err_t sensor_service_init(
    i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_service_started) {
        return ESP_OK;
    }

    if (s_snapshot_queue == NULL) {

        s_snapshot_queue = xQueueCreate(
            1,
            sizeof(sensor_snapshot_t)
        );

        if (s_snapshot_queue == NULL) {

            ESP_LOGE(
                TAG,
                "Cannot create sensor queue"
            );

            return ESP_ERR_NO_MEM;
        }
    }

    /* QMI8658 initialization */

    esp_err_t err = qmi8658_init(bus);

    s_qmi_ready = (err == ESP_OK);

    ESP_LOGI(
        TAG,
        "QMI8658: %s",
        s_qmi_ready ? "READY" : "UNAVAILABLE"
    );

    /* BMP280 initialization */

    err = bmp280_init(bus);

    s_bmp_ready = (err == ESP_OK);

    ESP_LOGI(
        TAG,
        "BMP280: %s",
        s_bmp_ready ? "READY" : "UNAVAILABLE"
    );

    /* MAX30102 initialization */

    err = max30102_init(bus);

    s_max_ready = (err == ESP_OK);

    ESP_LOGI(
        TAG,
        "MAX30102: %s",
        s_max_ready ? "READY" : "UNAVAILABLE"
    );

    /*
     * Start even if an individual sensor
     * is unavailable, so the others work.
     */
    BaseType_t result = xTaskCreate(
        sensor_task,
        "sensor_task",
        SENSOR_TASK_STACK_SIZE,
        NULL,
        SENSOR_TASK_PRIORITY,
        NULL
    );

    if (result != pdPASS) {

        ESP_LOGE(
            TAG,
            "Cannot create sensor task"
        );

        return ESP_ERR_NO_MEM;
    }

    s_service_started = true;

    ESP_LOGI(
        TAG,
        "Sensor service initialized"
    );

    return ESP_OK;
}

/* Original QMI-only interface */

bool sensor_service_get_latest(
    sensor_sample_t *sample)
{
    if (sample == NULL ||
        s_snapshot_queue == NULL) {

        return false;
    }

    sensor_snapshot_t snapshot;

    if (xQueuePeek(
            s_snapshot_queue,
            &snapshot,
            0
        ) != pdTRUE) {

        return false;
    }

    if (snapshot.qmi_status != SENSOR_STATUS_OK) {
        return false;
    }

    *sample = snapshot.qmi;

    return true;
}

/* Full three-sensor snapshot interface */

bool sensor_service_get_snapshot(
    sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL ||
        s_snapshot_queue == NULL) {

        return false;
    }

    return xQueuePeek(
        s_snapshot_queue,
        snapshot,
        0
    ) == pdTRUE;
}
