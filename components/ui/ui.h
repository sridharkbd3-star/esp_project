#ifndef UI_H
#define UI_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================
 * UI CONFIGURATION
 * ===================================================== */

#define UI_WIFI_SSID_SIZE       33
#define UI_WIFI_PASSWORD_SIZE   65
#define UI_WIFI_MAX_NETWORKS    20

/* =====================================================
 * UI EVENTS
 * ===================================================== */

typedef enum {

    /* Existing navigation events */

    UI_EVENT_START = 0,

    UI_EVENT_QMI,

    UI_EVENT_BMP,

    UI_EVENT_MAX,

    UI_EVENT_BACK,

    UI_EVENT_BLUETOOTH,

    /* Existing Bluetooth controls */

    UI_EVENT_BLUETOOTH_ON,

    UI_EVENT_BLUETOOTH_OFF,

    /* Dashboard swipe navigation */

    UI_EVENT_SWIPE_LEFT,

    UI_EVENT_SWIPE_RIGHT,

    /* Wi-Fi navigation */

    UI_EVENT_WIFI,

    /* Wi-Fi controls */

    UI_EVENT_WIFI_ON,

    UI_EVENT_WIFI_OFF,

    UI_EVENT_WIFI_SCAN,

    UI_EVENT_WIFI_NETWORK_SELECTED,

    UI_EVENT_WIFI_CONNECT,

    UI_EVENT_WIFI_DISCONNECT,

    UI_EVENT_WIFI_RECONNECT,

    UI_EVENT_WIFI_FORGET,

    UI_EVENT_WIFI_CHECK_INTERNET

} ui_event_t;

/* =====================================================
 * UI EVENT CALLBACK
 * ===================================================== */

typedef void (*ui_event_callback_t)(
    ui_event_t event,
    void *user_data
);

/* =====================================================
 * WIFI CONNECTION STATES
 * ===================================================== */

typedef enum {

    UI_WIFI_STATE_OFF = 0,

    UI_WIFI_STATE_IDLE,

    UI_WIFI_STATE_SCANNING,

    UI_WIFI_STATE_CONNECTING,

    UI_WIFI_STATE_CONNECTED,

    UI_WIFI_STATE_DISCONNECTED,

    UI_WIFI_STATE_ERROR

} ui_wifi_state_t;

/* =====================================================
 * WIFI INTERNET STATES
 * ===================================================== */

typedef enum {

    UI_WIFI_INTERNET_UNKNOWN = 0,

    UI_WIFI_INTERNET_CHECKING,

    UI_WIFI_INTERNET_AVAILABLE,

    UI_WIFI_INTERNET_UNAVAILABLE

} ui_wifi_internet_t;

/* =====================================================
 * WIFI NETWORK INFORMATION
 * ===================================================== */

typedef struct {

    char ssid[UI_WIFI_SSID_SIZE];

    int8_t rssi;

    uint8_t channel;

    bool password_required;

    bool supported;

} ui_wifi_network_t;

/* =====================================================
 * WIFI UI STATUS
 * ===================================================== */

typedef struct {

    bool available;

    bool enabled;

    bool connected;

    bool scanning;

    bool scan_complete;

    bool credentials_saved;

    ui_wifi_state_t state;

    ui_wifi_internet_t internet_state;

    char ssid[UI_WIFI_SSID_SIZE];

    char ip_address[16];

    int8_t rssi;

    uint8_t channel;

    uint16_t network_count;

    uint32_t retry_count;

    uint8_t disconnect_reason;

} ui_wifi_status_t;

/* =====================================================
 * UI INITIALIZATION
 * ===================================================== */

esp_err_t ui_init(void);

/* =====================================================
 * REGISTER EVENT CALLBACK
 * ===================================================== */

void ui_register_event_callback(
    ui_event_callback_t callback,
    void *user_data
);

/* =====================================================
 * EXISTING SCREEN NAVIGATION
 * ===================================================== */

void ui_show_home(void);

void ui_show_menu(void);

void ui_show_qmi(void);

void ui_show_bmp(void);

void ui_show_max(void);

void ui_show_bluetooth(void);

/* =====================================================
 * SECOND DASHBOARD PAGE
 * ===================================================== */

void ui_show_menu_page_2(void);

/* =====================================================
 * WIFI SCREEN NAVIGATION
 * ===================================================== */

void ui_show_wifi(void);

void ui_show_wifi_scan(void);

void ui_show_wifi_password(
    const char *ssid
);

/* =====================================================
 * QMI8658 STRUCTURED UPDATE
 * ===================================================== */

void ui_set_qmi_values(
    bool available,
    float ax,
    float ay,
    float az,
    float gx,
    float gy,
    float gz
);

/* =====================================================
 * BMP280 STRUCTURED UPDATE
 * ===================================================== */

void ui_set_bmp_values(
    bool available,
    float temperature_c,
    float pressure_hpa
);

/* =====================================================
 * MAX30100 STRUCTURED UPDATE
 * ===================================================== */

void ui_set_max_values(
    bool available,
    uint32_t red,
    uint32_t ir
);

/* =====================================================
 * BLUETOOTH STATUS UPDATE
 * ===================================================== */

void ui_set_bluetooth_status(
    bool available,
    bool enabled,
    bool advertising,
    bool connected,
    bool notifying,
    uint32_t notify_mask
);

/* =====================================================
 * WIFI STATUS UPDATE
 * ===================================================== */

void ui_set_wifi_status(
    const ui_wifi_status_t *status
);

/* =====================================================
 * UPDATE AVAILABLE WIFI NETWORK LIST
 * ===================================================== */

void ui_set_wifi_networks(
    const ui_wifi_network_t *networks,
    size_t network_count
);

/* =====================================================
 * GET SELECTED WIFI NETWORK
 * ===================================================== */

esp_err_t ui_get_selected_wifi_network(
    ui_wifi_network_t *network
);

/* =====================================================
 * GET ENTERED WIFI PASSWORD
 * ===================================================== */

esp_err_t ui_get_wifi_password(
    char *password,
    size_t password_size
);

/* =====================================================
 * CLEAR PASSWORD FIELD
 * ===================================================== */

void ui_clear_wifi_password(void);

/* =====================================================
 * DISPLAY WIFI MESSAGE
 * ===================================================== */

void ui_set_wifi_message(
    const char *message,
    bool is_error
);

/* =====================================================
 * LEGACY SENSOR INTERFACES
 * ===================================================== */

void ui_set_qmi_text(
    const char *text
);

void ui_set_bmp_text(
    const char *text
);

void ui_set_max_text(
    const char *text
);

/* =====================================================
 * BACKWARD COMPATIBILITY
 * ===================================================== */

void ui_set_sensor_text(
    const char *text
);

#ifdef __cplusplus
}
#endif

#endif /* UI_H */