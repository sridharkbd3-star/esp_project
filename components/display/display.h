
#ifndef DISPLAY_H
#define DISPLAY_H

#include "esp_err.h"
#include "driver/i2c_master.h"

/*
 * Initialize LCD hardware, touchscreen
 * and LVGL.
 *
 * The I2C bus is provided by the BSP.
 */
esp_err_t display_init(
    i2c_master_bus_handle_t bus_handle
);

/*
 * Process LVGL rendering and input events.
 * Call this only from the GUI task.
 */
void display_handler(void);

#endif /* DISPLAY_H */
