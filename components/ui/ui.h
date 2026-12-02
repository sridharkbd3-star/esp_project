#ifndef UI_H
#define UI_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_WIFI_SSID_SIZE          33
#define UI_WIFI_PASSWORD_SIZE      65
#define UI_WIFI_IP_SIZE            16
#define UI_WIFI_MAX_NETWORKS       20
#define UI_OTA_VERSION_SIZE        32
#define UI_OTA_RELEASE_NOTES_SIZE  256
#define UI_OTA_MESSAGE_SIZE        160

typedef enum {
    UI_EVENT_START = 0,
    UI_EVENT_QMI,
    UI_EVENT_BMP,
    UI_EVENT_MAX,
    UI_EVENT_BACK,
    UI_EVENT_BLUETOOTH,
    UI_EVENT_BLUETOOTH_ON,
    UI_EVENT_BLUETOOTH_OFF,
    UI_EVENT_SWIPE_LEFT,
    UI_EVENT_SWIPE_RIGHT,
    UI_EVENT_WIFI,
    UI_EVENT_WIFI_ON,
    UI_EVENT_WIFI_OFF,
    UI_EVENT_WIFI_SCAN,
    UI_EVENT_WIFI_NETWORK_SELECTED,
    UI_EVENT_WIFI_CONNECT,
    UI_EVENT_WIFI_DISCONNECT,
    UI_EVENT_WIFI_RECONNECT,
    UI_EVENT_WIFI_FORGET,
    UI_EVENT_WIFI_CHECK_INTERNET,
    UI_EVENT_OTA,
    UI_EVENT_OTA_START,
    UI_EVENT_OTA_CHECK
} ui_event_t;

typedef void (*ui_event_callback_t)(ui_event_t event, void *user_data);

typedef enum {
    UI_WIFI_STATE_OFF = 0,
    UI_WIFI_STATE_IDLE,
    UI_WIFI_STATE_SCANNING,
    UI_WIFI_STATE_CONNECTING,
    UI_WIFI_STATE_CONNECTED,
    UI_WIFI_STATE_DISCONNECTED,
    UI_WIFI_STATE_ERROR
} ui_wifi_state_t;

typedef enum {
    UI_WIFI_INTERNET_UNKNOWN = 0,
    UI_WIFI_INTERNET_CHECKING,
    UI_WIFI_INTERNET_AVAILABLE,
    UI_WIFI_INTERNET_UNAVAILABLE
} ui_wifi_internet_t;

typedef struct {
    char ssid[UI_WIFI_SSID_SIZE];
    int8_t rssi;
    uint8_t channel;
    bool password_required;
    bool supported;
} ui_wifi_network_t;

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
    char ip_address[UI_WIFI_IP_SIZE];
    int8_t rssi;
    uint8_t channel;
    uint16_t network_count;
    uint32_t retry_count;
    uint8_t disconnect_reason;
} ui_wifi_status_t;

typedef enum {
    UI_OTA_STATE_IDLE = 0,
    UI_OTA_STATE_CHECKING,
    UI_OTA_STATE_UP_TO_DATE,
    UI_OTA_STATE_UPDATE_AVAILABLE,
    UI_OTA_STATE_CONNECTING,
    UI_OTA_STATE_DOWNLOADING,
    UI_OTA_STATE_VERIFYING,
    UI_OTA_STATE_SUCCESS,
    UI_OTA_STATE_FAILED
} ui_ota_state_t;

typedef struct {
    bool wifi_connected;
    bool running;
    bool failed;
    bool completed;
    bool update_available;
    ui_ota_state_t state;
    uint8_t progress;
    int32_t bytes_downloaded;
    int32_t total_bytes;
    char current_version[UI_OTA_VERSION_SIZE];
    char latest_version[UI_OTA_VERSION_SIZE];
    char release_notes[UI_OTA_RELEASE_NOTES_SIZE];
    const char *message;
} ui_ota_status_t;

/* Initialization and navigation */
esp_err_t ui_init(void);
void ui_register_event_callback(ui_event_callback_t callback, void *user_data);
void ui_show_home(void);
void ui_show_menu(void);
void ui_show_menu_page_2(void);
void ui_show_qmi(void);
void ui_show_bmp(void);
void ui_show_max(void);
void ui_show_bluetooth(void);
void ui_show_wifi(void);
void ui_show_wifi_scan(void);
void ui_show_wifi_password(const char *ssid);
void ui_show_ota(void);

/* Sensor and Bluetooth display */
void ui_set_qmi_values(bool available, float ax, float ay, float az,
                       float gx, float gy, float gz);
void ui_set_bmp_values(bool available, float temperature_c, float pressure_hpa);
void ui_set_max_values(bool available, uint32_t red, uint32_t ir);
void ui_set_bluetooth_status(bool available, bool enabled, bool advertising,
                             bool connected, bool notifying, uint32_t notify_mask);

/* Wi-Fi display and input */
void ui_set_wifi_status(const ui_wifi_status_t *status);
void ui_set_wifi_networks(const ui_wifi_network_t *networks, size_t network_count);
esp_err_t ui_get_selected_wifi_network(ui_wifi_network_t *network);
esp_err_t ui_get_wifi_password(char *password, size_t password_size);
void ui_clear_wifi_password(void);
void ui_set_wifi_message(const char *message, bool is_error);

/* OTA status: call from the GUI task. The UI copies label text. */
void ui_set_ota_status(const ui_ota_status_t *status);
void ui_set_ota_message(const char *message, bool is_error);

/* Legacy sensor text interfaces */
void ui_set_qmi_text(const char *text);
void ui_set_bmp_text(const char *text);
void ui_set_max_text(const char *text);
void ui_set_sensor_text(const char *text);

#ifdef __cplusplus
}
#endif

#endif /* UI_H */
