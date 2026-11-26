
#ifndef I2C_SCANNER_H
#define I2C_SCANNER_H

#include "esp_err.h"
#include "driver/i2c_master.h"

/*
 * Scan the existing I2C bus.
 *
 * This function does not create or delete the bus.
 * It only checks which device addresses respond.
 */
esp_err_t i2c_scanner_scan(
    i2c_master_bus_handle_t bus
);

#endif
