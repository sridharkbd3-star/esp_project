
#include "i2c_scanner.h"

#include <stdint.h>

#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"

static const char *TAG = "I2C_SCANNER";

esp_err_t i2c_scanner_scan(
    i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        ESP_LOGE(TAG, "Invalid I2C bus handle");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "Starting I2C bus scan...");

    int device_count = 0;

    /*
     * Valid 7-bit I2C device addresses are
     * generally between 0x08 and 0x77.
     */
    for (uint8_t address = 0x08;
         address <= 0x77;
         address++) {

        esp_err_t err = i2c_master_probe(
            bus,
            address,
            100
        );

        if (err == ESP_OK) {

            ESP_LOGI(
                TAG,
                "Device found at address 0x%02X",
                address
            );

            device_count++;

        } else if (err == ESP_ERR_TIMEOUT) {

            ESP_LOGW(
                TAG,
                "Timeout while probing 0x%02X",
                address
            );
        }
    }

    ESP_LOGI(
        TAG,
        "I2C scan completed. Devices found: %d",
        device_count
    );

    return ESP_OK;
}
