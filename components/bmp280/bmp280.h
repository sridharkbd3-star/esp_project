
#ifndef BMP280_H
#define BMP280_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float temperature_c;
    float pressure_hpa;
} bmp280_data_t;

/*
 * Initialize BMP280/BME280 temperature and
 * pressure functionality on an existing I2C bus.
 *
 * The bus belongs to the board component.
 */
esp_err_t bmp280_init(i2c_master_bus_handle_t bus);

/*
 * Read the latest temperature and pressure.
 *
 * Call repeatedly from sensor_service.
 */
esp_err_t bmp280_read(bmp280_data_t *data);

/*
 * Returns true when initialization succeeded.
 */
bool bmp280_is_initialized(void);

#ifdef __cplusplus
}
#endif

#endif
