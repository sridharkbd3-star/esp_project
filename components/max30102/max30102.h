
#ifndef MAX30102_H
#define MAX30102_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t red;
    uint32_t ir;
} max30102_sample_t;

typedef enum {
    MAX_SENSOR_UNKNOWN = 0,
    MAX_SENSOR_30100,
    MAX_SENSOR_30102
} max_sensor_type_t;

/* Initialize and automatically identify sensor */
esp_err_t max30102_init(
    i2c_master_bus_handle_t bus
);

/* Read available RED/IR sample pairs */
esp_err_t max30102_read_fifo(
    max30102_sample_t *samples,
    size_t max_samples,
    size_t *count
);

/* Read one sample */
esp_err_t max30102_read(
    max30102_sample_t *sample
);

/* Detected FIFO overflow episodes */
uint32_t max30102_get_overflow_count(void);

/* Initialization status */
bool max30102_is_initialized(void);

/* Identified sensor model */
max_sensor_type_t max30102_get_sensor_type(void);

#ifdef __cplusplus
}
#endif

#endif
