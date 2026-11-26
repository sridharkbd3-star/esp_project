
#ifndef SENSOR_SERVICE_H
#define SENSOR_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Existing QMI8658 data interface */

typedef struct {
    float x;
    float y;
    float z;
} sensor_vector3_t;

typedef struct {
    sensor_vector3_t accel;
    sensor_vector3_t gyro;
} sensor_sample_t;

/* New BMP280 data interface */

typedef struct {
    float temperature_c;
    float pressure_hpa;
} sensor_bmp_data_t;

/* New MAX30102 data interface */

typedef struct {
    uint32_t red;
    uint32_t ir;
} sensor_max_data_t;

/* Sensor state */

typedef enum {
    SENSOR_STATUS_NOT_INITIALIZED = 0,
    SENSOR_STATUS_OK,
    SENSOR_STATUS_ERROR
} sensor_status_t;

/* Complete snapshot for all sensors */

typedef struct {
    sensor_sample_t qmi;
    sensor_bmp_data_t bmp;
    sensor_max_data_t max;

    sensor_status_t qmi_status;
    sensor_status_t bmp_status;
    sensor_status_t max_status;

    uint32_t qmi_update_ms;
    uint32_t bmp_update_ms;
    uint32_t max_update_ms;

    uint32_t max_fifo_overflow_count;
} sensor_snapshot_t;

/*
 * Initialize all sensor drivers and start
 * continuous sampling.
 *
 * The bus is created and owned by board.c.
 */
esp_err_t sensor_service_init(
    i2c_master_bus_handle_t bus
);

/*
 * Existing API for QMI readings.
 *
 * Returns true when valid data is available.
 */
bool sensor_service_get_latest(
    sensor_sample_t *sample
);

/*
 * New API: get all sensor readings and statuses.
 *
 * Safe to call from the LVGL task.
 */
bool sensor_service_get_snapshot(
    sensor_snapshot_t *snapshot
);

#ifdef __cplusplus
}
#endif

#endif
