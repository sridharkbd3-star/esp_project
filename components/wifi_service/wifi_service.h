#ifndef WIFI_SERVICE_H
#define WIFI_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================
 * WIFI SERVICE CONFIGURATION
 * ===================================================== */

#define WIFI_SERVICE_SSID_SIZE        33
#define WIFI_SERVICE_PASSWORD_SIZE    65
#define WIFI_SERVICE_IP_SIZE          16

#define WIFI_SERVICE_MAX_NETWORKS     20
#define WIFI_SERVICE_MAX_RETRIES      5

/* =====================================================
 * WIFI CONNECTION STATES
 * ===================================================== */

typedef enum {

    WIFI_SERVICE_STATE_OFF = 0,
    WIFI_SERVICE_STATE_IDLE,
    WIFI_SERVICE_STATE_SCANNING,
    WIFI_SERVICE_STATE_CONNECTING,
    WIFI_SERVICE_STATE_CONNECTED,
    WIFI_SERVICE_STATE_DISCONNECTED,
    WIFI_SERVICE_STATE_ERROR

} wifi_service_state_t;

/* =====================================================
 * WIFI SECURITY TYPES
 * ===================================================== */

typedef enum {

    WIFI_SERVICE_SECURITY_OPEN = 0,
    WIFI_SERVICE_SECURITY_WEP,
    WIFI_SERVICE_SECURITY_WPA,
    WIFI_SERVICE_SECURITY_WPA2,
    WIFI_SERVICE_SECURITY_WPA3,
    WIFI_SERVICE_SECURITY_WPA_WPA2,
    WIFI_SERVICE_SECURITY_WPA2_WPA3,
    WIFI_SERVICE_SECURITY_ENTERPRISE,
    WIFI_SERVICE_SECURITY_UNKNOWN

} wifi_service_security_t;

/* =====================================================
 * INTERNET CONNECTIVITY STATE
 * ===================================================== */

typedef enum {

    WIFI_SERVICE_INTERNET_UNKNOWN = 0,
    WIFI_SERVICE_INTERNET_CHECKING,
    WIFI_SERVICE_INTERNET_AVAILABLE,
    WIFI_SERVICE_INTERNET_UNAVAILABLE

} wifi_service_internet_t;

/* =====================================================
 * SCANNED NETWORK INFORMATION
 * ===================================================== */

typedef struct {

    char ssid[WIFI_SERVICE_SSID_SIZE];

    uint8_t bssid[6];

    int8_t rssi;

    uint8_t channel;

    wifi_service_security_t security;

    bool password_required;

} wifi_service_network_t;

/* =====================================================
 * WIFI SERVICE STATUS
 * ===================================================== */

typedef struct {

    bool initialized;

    bool enabled;

    bool connected;

    bool scanning;

    bool scan_complete;

    bool credentials_saved;

    wifi_service_state_t state;

    wifi_service_internet_t internet_state;

    char ssid[WIFI_SERVICE_SSID_SIZE];

    char ip_address[WIFI_SERVICE_IP_SIZE];

    char gateway[WIFI_SERVICE_IP_SIZE];

    char netmask[WIFI_SERVICE_IP_SIZE];

    int8_t rssi;

    uint8_t channel;

    uint16_t network_count;

    uint32_t retry_count;

    uint8_t disconnect_reason;

} wifi_service_status_t;

/* =====================================================
 * INITIALIZE WIFI SERVICE
 * ===================================================== */

esp_err_t wifi_service_init(void);

/* =====================================================
 * ENABLE OR DISABLE WIFI
 * ===================================================== */

esp_err_t wifi_service_set_enabled(
    bool enabled
);

/* =====================================================
 * START ASYNCHRONOUS WIFI SCAN
 * ===================================================== */

esp_err_t wifi_service_start_scan(void);

/* =====================================================
 * RETRIEVE SCANNED NETWORKS
 * ===================================================== */

esp_err_t wifi_service_get_scan_results(
    wifi_service_network_t *networks,
    size_t max_networks,
    size_t *network_count
);

/* =====================================================
 * CONNECT TO SELECTED NETWORK
 * ===================================================== */

esp_err_t wifi_service_connect(
    const char *ssid,
    const char *password,
    bool save_credentials
);

/* =====================================================
 * DISCONNECT CURRENT NETWORK
 * ===================================================== */

esp_err_t wifi_service_disconnect(void);

/* =====================================================
 * RECONNECT USING SAVED CREDENTIALS
 * ===================================================== */

esp_err_t wifi_service_reconnect(void);

/* =====================================================
 * FORGET SAVED NETWORK
 * ===================================================== */

esp_err_t wifi_service_forget_network(void);

/* =====================================================
 * CHECK INTERNET CONNECTIVITY
 * ===================================================== */

esp_err_t wifi_service_check_internet(void);

/* =====================================================
 * GET CURRENT WIFI STATUS
 * ===================================================== */

esp_err_t wifi_service_get_status(
    wifi_service_status_t *status
);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_SERVICE_H */