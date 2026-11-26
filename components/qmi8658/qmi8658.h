
#ifndef QMI8658_H
#define QMI8658_H

#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct {
    float x;
    float y;
    float z;
} AccelData_t;

esp_err_t qmi8658_init(i2c_master_bus_handle_t bus_handle);
esp_err_t qmi8658_read_accel(AccelData_t *accel);
esp_err_t qmi8658_read_gyro(AccelData_t *gyro);

#endif
