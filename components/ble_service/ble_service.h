#ifndef BLE_SERVICE_H
#define BLE_SERVICE_H
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool enabled;
    bool advertising;
    bool connected;
    bool notifying;
    uint32_t notify_mask;
} ble_status_t;

esp_err_t ble_service_start(void);
esp_err_t ble_service_stop(void);
bool ble_service_radio_idle(void);
esp_err_t ble_service_set_enabled(bool enabled);
esp_err_t ble_service_get_status(ble_status_t *status);
#ifdef __cplusplus
}
#endif
#endif
