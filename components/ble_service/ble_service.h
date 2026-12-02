#ifndef BLE_SERVICE_H
#define BLE_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_DATA_MAX_SIZE 20U

typedef struct {
    bool enabled;
    bool advertising;
    bool connected;
    bool notifying;
    uint32_t notify_mask;
} ble_status_t;

/* Initialize Bluetooth */
esp_err_t ble_service_start(void);

/* Stop Bluetooth and release memory */
esp_err_t ble_service_stop(void);

/* Check whether Bluetooth resources are released */
bool ble_service_radio_idle(void);

/* Enable or disable Bluetooth */
esp_err_t ble_service_set_enabled(bool enabled);

/* Retrieve Bluetooth status */
esp_err_t ble_service_get_status(
    ble_status_t *status
);

/* Queue data for transmission */
esp_err_t ble_service_send(
    const uint8_t *data,
    size_t length
);

/* Retrieve latest received data */
esp_err_t ble_service_receive(
    uint8_t *data,
    size_t capacity,
    size_t *length
);

#ifdef __cplusplus
}
#endif

#endif