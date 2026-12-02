#include "app.h"
#include "app_state.h"

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"

#include "board.h"
#include "display.h"
#include "ui.h"
#include "sensor_service.h"
#include "i2c_scanner.h"
#include "speaker_test.h"
#include "voice_recognition.h"
#include "ble_service.h"
#include "wifi_service.h"
#include "ota_service.h"

/* Worker-owned radio readiness; implemented in wifi_service.c. */
extern bool wifi_service_radio_idle(void);

/* =====================================================
 * APPLICATION CONFIGURATION
 * ===================================================== */

#define APP_GUI_TASK_STACK_SIZE    16384
#define APP_GUI_TASK_PRIORITY      4
#define APP_GUI_TASK_CORE          0

#define APP_GUI_PERIOD_MS          20
#define APP_SENSOR_REFRESH_MS      200

#define APP_AUDIO_TASK_STACK_SIZE  4096
#define APP_AUDIO_TASK_PRIORITY    5
#define APP_AUDIO_TASK_CORE        1

#define APP_AUDIO_QUEUE_LENGTH     1
#define APP_VOICE_QUEUE_LENGTH     1

#define AUDIO_COOLDOWN_MS          400

#define BLE_MIN_INTERNAL_RAM       (52U * 1024U)
#define BLE_MIN_LARGEST_BLOCK      (8U * 1024U)

#define OTA_BOOT_CHECK_TIMEOUT_MS  10000
#define OTA_BOOT_CHECK_PERIOD_MS   100

static const char *TAG = "APP";

/* =====================================================
 * APPLICATION STATE
 * ===================================================== */

static app_state_t s_current_state = APP_STATE_HOME;

typedef enum {
    APP_VOICE_STARTED = 0,
    APP_VOICE_QMI,
    APP_VOICE_BMP,
    APP_VOICE_MAX
} app_voice_t;

static QueueHandle_t s_audio_queue = NULL;
static QueueHandle_t s_voice_queue = NULL;

static atomic_bool s_audio_busy =
    ATOMIC_VAR_INIT(false);

static atomic_bool s_ble_initialized =
    ATOMIC_VAR_INIT(false);

static atomic_bool s_wifi_initialized =
    ATOMIC_VAR_INIT(false);

static atomic_bool s_voice_started =
    ATOMIC_VAR_INIT(false);

static atomic_bool s_startup_complete =
    ATOMIC_VAR_INIT(false);

static atomic_bool s_sensor_initialized =
    ATOMIC_VAR_INIT(false);

/* =====================================================
 * WIFI APPLICATION DATA
 * ===================================================== */

/* OTA session state is owned by the GUI task. */
static bool s_ota_session = false;
static bool s_ota_boot_allowed = false;
static bool s_ota_initialized = false;
static atomic_uint s_gui_heartbeat = ATOMIC_VAR_INIT(0);

static ui_wifi_network_t s_selected_wifi_network;

static bool s_wifi_network_selected = false;

static wifi_service_network_t
    s_wifi_scan_results[WIFI_SERVICE_MAX_NETWORKS];

static ui_wifi_network_t
    s_ui_wifi_networks[UI_WIFI_MAX_NETWORKS];

/* =====================================================
 * FORWARD DECLARATIONS
 * ===================================================== */

static void app_update_bluetooth(void);
static void app_update_wifi(void);
static void app_set_state(app_state_t new_state);
static void app_handle_navigation(ui_event_t event);

/* =====================================================
 * MEMORY DIAGNOSTICS
 * ===================================================== */

static void app_log_memory(const char *stage)
{
    ESP_LOGI(
        TAG,
        "%s | Internal: %u | Largest: %u | DMA: %u | PSRAM: %u",
        stage,

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
        ),

        (unsigned int)heap_caps_get_largest_free_block(
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT
        ),

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA
        ),

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
        )
    );
}

/* =====================================================
 * CLEAR SENSITIVE TEMPORARY DATA
 * ===================================================== */

static void app_clear_buffer(void *buffer, size_t size)
{
    volatile unsigned char *ptr =
        (volatile unsigned char *)buffer;

    while (size > 0) {
        *ptr++ = 0;
        size--;
    }
}

/* =====================================================
 * VOICE PAUSE AND RESUME
 * ===================================================== */

static void app_pause_voice(void)
{
    if (atomic_load(&s_voice_started)) {

        voice_recognition_pause();
    }
}

static void app_resume_voice(void)
{
    if (atomic_load(&s_voice_started)) {

        voice_recognition_resume();
    }
}

/* =====================================================
 * AUDIO TASK - CORE 1
 * ===================================================== */

static void app_audio_task(void *arg)
{
    (void)arg;

    app_voice_t voice;

    ESP_LOGI(
        TAG,
        "Audio task started on Core %d",
        xPortGetCoreID()
    );

    while (true) {

        if (
            xQueueReceive(
                s_audio_queue,
                &voice,
                portMAX_DELAY
            ) != pdTRUE
        ) {
            continue;
        }

        app_pause_voice();

        ESP_LOGI(TAG, "Speaker active");

        esp_err_t err = ESP_OK;

        switch (voice) {

            case APP_VOICE_STARTED:

                err = speaker_play_started();

                break;

            case APP_VOICE_QMI:

                err = speaker_play_qmi();

                break;

            case APP_VOICE_BMP:

                err = speaker_play_bmp();

                break;

            case APP_VOICE_MAX:

                err = speaker_play_max();

                break;

            default:

                err = ESP_ERR_INVALID_ARG;

                break;
        }

        if (err != ESP_OK) {

            ESP_LOGW(
                TAG,
                "Speaker error: %s",
                esp_err_to_name(err)
            );
        }

        vTaskDelay(
            pdMS_TO_TICKS(AUDIO_COOLDOWN_MS)
        );

        if (s_voice_queue != NULL) {

            xQueueReset(s_voice_queue);
        }

        app_resume_voice();

        atomic_store(
            &s_audio_busy,
            false
        );

        ESP_LOGI(
            TAG,
            "Speaker finished"
        );
    }
}

/* =====================================================
 * REQUEST AUDIO RESPONSE
 * ===================================================== */

static void app_request_voice(app_voice_t voice)
{
    if (s_ota_session || ota_service_is_running()) return;
    if (!atomic_load(&s_startup_complete)) {

        return;
    }

    if (s_audio_queue == NULL) {

        ESP_LOGW(
            TAG,
            "Audio queue unavailable"
        );

        return;
    }

    bool expected = false;

    if (
        !atomic_compare_exchange_strong(
            &s_audio_busy,
            &expected,
            true
        )
    ) {

        ESP_LOGW(
            TAG,
            "Speaker busy"
        );

        return;
    }

    app_pause_voice();

    if (s_voice_queue != NULL) {

        xQueueReset(s_voice_queue);
    }

    if (
        xQueueSend(
            s_audio_queue,
            &voice,
            0
        ) != pdTRUE
    ) {

        ESP_LOGW(
            TAG,
            "Audio queue send failed"
        );

        app_resume_voice();

        atomic_store(
            &s_audio_busy,
            false
        );
    }
}

/* =====================================================
 * BLUETOOTH STATUS
 *
 * Bluetooth is available for user activation even
 * before the NimBLE stack has been initialized.
 * ===================================================== */

static void app_update_bluetooth(void)
{
    ble_status_t status = {0};

    if (!atomic_load(&s_ble_initialized)) {

        ui_set_bluetooth_status(
            true,
            !ble_service_radio_idle(),
            false,
            false,
            false,
            0
        );

        return;
    }

    esp_err_t result =
        ble_service_get_status(&status);

    if (result != ESP_OK) {

        ui_set_bluetooth_status(
            true,
            !ble_service_radio_idle(),
            false,
            false,
            false,
            0
        );

        return;
    }

    ui_set_bluetooth_status(
        true,
        status.enabled,
        status.advertising,
        status.connected,
        status.notifying,
        status.notify_mask
    );
}

/* =====================================================
 * BLUETOOTH LAZY INITIALIZATION
 * ===================================================== */

static esp_err_t app_initialize_bluetooth(void)
{
    if (atomic_load(&s_ble_initialized)) {

        return ESP_OK;
    }

    if (atomic_load(&s_audio_busy)) {

        ESP_LOGW(
            TAG,
            "Cannot initialize BLE during speaker playback"
        );

        return ESP_ERR_INVALID_STATE;
    }

    if (!wifi_service_radio_idle()) {
        ESP_LOGW(TAG, "Turn Wi-Fi OFF and wait for driver release before BLE ON");
        return ESP_ERR_INVALID_STATE;
    }

    wifi_service_status_t wifi_status = {0};

    if (atomic_load(&s_wifi_initialized)) {

        esp_err_t wifi_result =
            wifi_service_get_status(
                &wifi_status
            );

        if (wifi_result != ESP_OK) {

            ESP_LOGW(
                TAG,
                "Unable to determine Wi-Fi state"
            );

            return wifi_result;
        }

        if (wifi_status.enabled) {

            ESP_LOGW(
                TAG,
                "Turn Wi-Fi OFF before initializing BLE"
            );

            return ESP_ERR_INVALID_STATE;
        }
    }

    size_t internal_free =
        heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        );

    size_t largest_internal =
        heap_caps_get_largest_free_block(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        );

    app_log_memory(
        "Before lazy BLE initialization"
    );

    if (
        internal_free < BLE_MIN_INTERNAL_RAM ||
        largest_internal < BLE_MIN_LARGEST_BLOCK
    ) {

        ESP_LOGW(
            TAG,
            "Insufficient internal memory for BLE"
        );

        ESP_LOGW(
            TAG,
            "Free: %u, largest: %u",

            (unsigned int)internal_free,

            (unsigned int)largest_internal
        );

        return ESP_ERR_NO_MEM;
    }

    esp_err_t result =
        ble_service_start();

    if (result != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Bluetooth initialization failed: %s",

            esp_err_to_name(result)
        );

        app_log_memory(
            "BLE initialization failed"
        );

        return result;
    }

    atomic_store(
        &s_ble_initialized,
        true
    );

    ESP_LOGI(
        TAG,
        "Bluetooth service initialized"
    );

    app_log_memory(
        "After lazy BLE initialization"
    );

    return ESP_OK;
}

/* =====================================================
 * BLUETOOTH ON/OFF
 * ===================================================== */

static void app_set_bluetooth_enabled(bool enabled)
{
    ESP_LOGI(TAG, "Bluetooth requested: %s", enabled ? "ON" : "OFF");
    if (!enabled) {
        esp_err_t err = ble_service_stop();
        if (err == ESP_OK) {
            atomic_store(&s_ble_initialized, false);
            app_log_memory("BLE OFF; resources released");
        } else {
            ESP_LOGE(TAG, "BLE shutdown failed: %s", esp_err_to_name(err));
        }
        app_update_bluetooth();
        return;
    }
    if (!wifi_service_radio_idle()) {
        ESP_LOGW(TAG, "Wi-Fi must be fully OFF before BLE ON");
        app_update_bluetooth();
        return;
    }
    esp_err_t err = app_initialize_bluetooth();
    if (err == ESP_OK) err = ble_service_set_enabled(true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Bluetooth ON failed: %s", esp_err_to_name(err));
    }
    app_update_bluetooth();
}

/* =====================================================
 * WIFI STATE CONVERSION
 * ===================================================== */

static ui_wifi_state_t app_convert_wifi_state(
    wifi_service_state_t state)
{
    switch (state) {

        case WIFI_SERVICE_STATE_OFF:

            return UI_WIFI_STATE_OFF;

        case WIFI_SERVICE_STATE_IDLE:

            return UI_WIFI_STATE_IDLE;

        case WIFI_SERVICE_STATE_SCANNING:

            return UI_WIFI_STATE_SCANNING;

        case WIFI_SERVICE_STATE_CONNECTING:

            return UI_WIFI_STATE_CONNECTING;

        case WIFI_SERVICE_STATE_CONNECTED:

            return UI_WIFI_STATE_CONNECTED;

        case WIFI_SERVICE_STATE_DISCONNECTED:

            return UI_WIFI_STATE_DISCONNECTED;

        case WIFI_SERVICE_STATE_ERROR:

        default:

            return UI_WIFI_STATE_ERROR;
    }
}

/* =====================================================
 * INTERNET STATE CONVERSION
 * ===================================================== */

static ui_wifi_internet_t app_convert_internet_state(
    wifi_service_internet_t state)
{
    switch (state) {

        case WIFI_SERVICE_INTERNET_CHECKING:

            return UI_WIFI_INTERNET_CHECKING;

        case WIFI_SERVICE_INTERNET_AVAILABLE:

            return UI_WIFI_INTERNET_AVAILABLE;

        case WIFI_SERVICE_INTERNET_UNAVAILABLE:

            return UI_WIFI_INTERNET_UNAVAILABLE;

        case WIFI_SERVICE_INTERNET_UNKNOWN:

        default:

            return UI_WIFI_INTERNET_UNKNOWN;
    }
}

/* =====================================================
 * SUPPORTED WIFI SECURITY TYPES
 * ===================================================== */

static bool app_wifi_security_supported(
    wifi_service_security_t security)
{
    switch (security) {

        case WIFI_SERVICE_SECURITY_OPEN:
        case WIFI_SERVICE_SECURITY_WPA:
        case WIFI_SERVICE_SECURITY_WPA2:
        case WIFI_SERVICE_SECURITY_WPA3:
        case WIFI_SERVICE_SECURITY_WPA_WPA2:
        case WIFI_SERVICE_SECURITY_WPA2_WPA3:

            return true;

        case WIFI_SERVICE_SECURITY_WEP:
        case WIFI_SERVICE_SECURITY_ENTERPRISE:
        case WIFI_SERVICE_SECURITY_UNKNOWN:

        default:

            return false;
    }
}

/* =====================================================
 * UPDATE WIFI NETWORK LIST
 * ===================================================== */

static void app_update_wifi_networks(void)
{
    size_t network_count = 0;

    esp_err_t result =
        wifi_service_get_scan_results(
            s_wifi_scan_results,

            WIFI_SERVICE_MAX_NETWORKS,

            &network_count
        );

    if (result != ESP_OK) {

        return;
    }

    if (network_count > UI_WIFI_MAX_NETWORKS) {

        network_count =
            UI_WIFI_MAX_NETWORKS;
    }

    memset(
        s_ui_wifi_networks,
        0,
        sizeof(s_ui_wifi_networks)
    );

    for (size_t i = 0; i < network_count; i++) {

        const wifi_service_network_t *source =
            &s_wifi_scan_results[i];

        ui_wifi_network_t *destination =
            &s_ui_wifi_networks[i];

        snprintf(
            destination->ssid,

            sizeof(destination->ssid),

            "%.*s",

            WIFI_SERVICE_SSID_SIZE - 1,

            source->ssid
        );

        destination->rssi =
            source->rssi;

        destination->channel =
            source->channel;

        destination->password_required =
            source->password_required;

        destination->supported =
            app_wifi_security_supported(
                source->security
            );
    }

    ui_set_wifi_networks(
        s_ui_wifi_networks,
        network_count
    );
}

/* =====================================================
 * UPDATE WIFI STATUS
 * ===================================================== */

static void app_update_wifi(void)
{
    ui_wifi_status_t ui_status = {0};

    ui_status.state =
        UI_WIFI_STATE_OFF;

    ui_status.internet_state =
        UI_WIFI_INTERNET_UNKNOWN;

    if (!atomic_load(&s_wifi_initialized)) {

        ui_status.available = false;

        ui_set_wifi_status(
            &ui_status
        );

        return;
    }

    wifi_service_status_t status = {0};

    esp_err_t result =
        wifi_service_get_status(
            &status
        );

    if (result != ESP_OK) {

        ui_status.available = false;

        ui_set_wifi_status(
            &ui_status
        );

        return;
    }

    ui_status.available =
        status.initialized;

    ui_status.enabled =
        status.enabled;

    ui_status.connected =
        status.connected;

    ui_status.scanning =
        status.scanning;

    ui_status.scan_complete =
        status.scan_complete;

    ui_status.credentials_saved =
        status.credentials_saved;

    ui_status.state =
        app_convert_wifi_state(
            status.state
        );

    ui_status.internet_state =
        app_convert_internet_state(
            status.internet_state
        );

    ui_status.rssi =
        status.rssi;

    ui_status.channel =
        status.channel;

    ui_status.network_count =
        status.network_count;

    ui_status.retry_count =
        status.retry_count;

    ui_status.disconnect_reason =
        status.disconnect_reason;

    snprintf(
        ui_status.ssid,

        sizeof(ui_status.ssid),

        "%.*s",

        WIFI_SERVICE_SSID_SIZE - 1,

        status.ssid
    );

    snprintf(
        ui_status.ip_address,

        sizeof(ui_status.ip_address),

        "%.*s",

        WIFI_SERVICE_IP_SIZE - 1,

        status.ip_address
    );

    ui_set_wifi_status(
        &ui_status
    );

    if (
        s_current_state == APP_STATE_WIFI_SCAN &&
        status.enabled &&
        status.scan_complete &&
        !status.scanning
    ) {

        app_update_wifi_networks();
    }
}

/* =====================================================
 * WIFI AVAILABILITY CHECK
 * ===================================================== */

static bool app_wifi_ready(void)
{
    if (!atomic_load(&s_wifi_initialized)) {

        ui_set_wifi_message(
            "Wi-Fi service unavailable",
            true
        );

        return false;
    }

    return true;
}

/* =====================================================
 * WIFI ERROR HANDLER
 * ===================================================== */

static void app_wifi_request_error(
    const char *operation,
    esp_err_t result)
{
    ESP_LOGW(
        TAG,

        "%s failed: %s",

        operation,

        esp_err_to_name(result)
    );

    switch (result) {

        case ESP_ERR_INVALID_STATE:

            ui_set_wifi_message(
                "Wi-Fi not ready",
                true
            );

            break;

        case ESP_ERR_INVALID_ARG:

            ui_set_wifi_message(
                "Invalid Wi-Fi input",
                true
            );

            break;

        case ESP_ERR_TIMEOUT:

            ui_set_wifi_message(
                "Wi-Fi request timeout",
                true
            );

            break;

        case ESP_ERR_NO_MEM:

            ui_set_wifi_message(
                "Insufficient memory",
                true
            );

            break;

        default:

            ui_set_wifi_message(
                "Wi-Fi request failed",
                true
            );

            break;
    }
}

/* =====================================================
 * WIFI ON/OFF
 * ===================================================== */

static void app_set_wifi_enabled(bool enabled)
{
    if (!app_wifi_ready()) {

        app_update_wifi();

        return;
    }

    ESP_LOGI(
        TAG,

        "Wi-Fi requested: %s",

        enabled ? "ON" : "OFF"
    );

    if (enabled && !ble_service_radio_idle()) {
        ui_set_wifi_message("Turn Bluetooth OFF first", true);
        ESP_LOGW(TAG, "Wi-Fi ON blocked: BLE resources still allocated");
        app_update_wifi();
        return;
    }

    app_log_memory(
        enabled
            ? "Before Wi-Fi ON request"
            : "Before Wi-Fi OFF request"
    );

    esp_err_t result =
        wifi_service_set_enabled(
            enabled
        );

    if (result != ESP_OK) {

        app_update_wifi();

        app_wifi_request_error(
            "Wi-Fi control",
            result
        );

        return;
    }

    if (!enabled) {

        s_wifi_network_selected = false;

        memset(
            &s_selected_wifi_network,

            0,

            sizeof(s_selected_wifi_network)
        );

        ui_clear_wifi_password();
    }

    ui_set_wifi_message(
        enabled
            ? "Enabling Wi-Fi..."
            : "Disabling Wi-Fi...",

        false
    );
}

/* =====================================================
 * START WIFI SCAN
 * ===================================================== */

static void app_start_wifi_scan(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    wifi_service_status_t status = {0};

    esp_err_t result =
        wifi_service_get_status(
            &status
        );

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi status",
            result
        );

        return;
    }

    if (!status.enabled) {

        ui_set_wifi_message(
            "Turn on Wi-Fi first",
            true
        );

        return;
    }

    if (status.scanning) {

        ui_set_wifi_message(
            "Scan already running",
            false
        );

        return;
    }

    if (
        status.state ==
        WIFI_SERVICE_STATE_CONNECTING
    ) {

        ui_set_wifi_message(
            "Connection in progress",
            true
        );

        return;
    }

    result =
        wifi_service_start_scan();

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi scan",
            result
        );

        return;
    }

    s_wifi_network_selected = false;

    memset(
        &s_selected_wifi_network,

        0,

        sizeof(s_selected_wifi_network)
    );

    app_set_state(
        APP_STATE_WIFI_SCAN
    );

    ui_set_wifi_networks(
        NULL,
        0
    );

    ui_set_wifi_message(
        "Scanning networks...",
        false
    );

    ESP_LOGI(
        TAG,
        "Wi-Fi scan request accepted"
    );

    app_log_memory(
        "After Wi-Fi scan request"
    );
}

/* =====================================================
 * WIFI PASSWORD VALIDATION
 * ===================================================== */

static bool app_wifi_password_valid(
    const char *password)
{
    if (password == NULL) {

        return false;
    }

    size_t length =
        strlen(password);

    if (length >= 8 && length <= 63) {

        return true;
    }

    if (length == 64) {

        for (size_t i = 0; i < length; i++) {

            char c = password[i];

            bool is_hex =

                (c >= '0' && c <= '9') ||

                (c >= 'a' && c <= 'f') ||

                (c >= 'A' && c <= 'F');

            if (!is_hex) {

                return false;
            }
        }

        return true;
    }

    return false;
}

/* =====================================================
 * CONNECT SELECTED WIFI NETWORK
 * ===================================================== */

static void app_connect_selected_wifi(
    const char *password)
{
    if (!app_wifi_ready()) {

        return;
    }

    if (
        !s_wifi_network_selected ||
        s_selected_wifi_network.ssid[0] == '\0'
    ) {

        ui_set_wifi_message(
            "Select a network first",
            true
        );

        return;
    }

    if (!s_selected_wifi_network.supported) {

        ui_set_wifi_message(
            "Unsupported security",
            true
        );

        return;
    }

    if (password == NULL) {

        password = "";
    }

    if (
        s_selected_wifi_network.password_required &&
        !app_wifi_password_valid(password)
    ) {

        ui_set_wifi_message(
            "Invalid password length",
            true
        );

        return;
    }

    esp_err_t result =
        wifi_service_connect(
            s_selected_wifi_network.ssid,

            password,

            true
        );

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi connection",
            result
        );

        return;
    }

    ESP_LOGI(
        TAG,

        "Connection requested for SSID: %s",

        s_selected_wifi_network.ssid
    );

    ui_clear_wifi_password();

    s_wifi_network_selected = false;

    memset(
        &s_selected_wifi_network,

        0,

        sizeof(s_selected_wifi_network)
    );

    app_set_state(
        APP_STATE_WIFI
    );

    ui_set_wifi_message(
        "Connecting...",
        false
    );
}

/* =====================================================
 * SELECT WIFI NETWORK
 * ===================================================== */

static void app_select_wifi_network(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    ui_wifi_network_t network = {0};

    esp_err_t result =
        ui_get_selected_wifi_network(
            &network
        );

    if (result != ESP_OK) {

        ui_set_wifi_message(
            "Select a valid network",
            true
        );

        return;
    }

    if (!network.supported) {

        ui_set_wifi_message(
            "Unsupported security",
            true
        );

        return;
    }

    if (network.ssid[0] == '\0') {

        ui_set_wifi_message(
            "Invalid network name",
            true
        );

        return;
    }

    s_selected_wifi_network =
        network;

    s_wifi_network_selected =
        true;

    ESP_LOGI(
        TAG,

        "Network selected: %s",

        network.ssid
    );

    if (network.password_required) {

        app_set_state(
            APP_STATE_WIFI_PASSWORD
        );

    } else {

        app_connect_selected_wifi("");
    }
}

/* =====================================================
 * SUBMIT WIFI PASSWORD
 * ===================================================== */

static void app_submit_wifi_password(void)
{
    if (!s_wifi_network_selected) {

        ui_set_wifi_message(
            "No network selected",
            true
        );

        return;
    }

    char password[
        WIFI_SERVICE_PASSWORD_SIZE
    ] = {0};

    esp_err_t result =
        ui_get_wifi_password(
            password,

            sizeof(password)
        );

    if (result != ESP_OK) {

        ui_set_wifi_message(
            "Unable to read password",
            true
        );

        app_clear_buffer(
            password,

            sizeof(password)
        );

        return;
    }

    if (!app_wifi_password_valid(password)) {

        ui_set_wifi_message(
            "Use 8-63 chars or 64 hex",
            true
        );

        app_clear_buffer(
            password,

            sizeof(password)
        );

        return;
    }

    app_connect_selected_wifi(
        password
    );

    app_clear_buffer(
        password,

        sizeof(password)
    );
}

/* =====================================================
 * DISCONNECT WIFI
 * ===================================================== */

static void app_disconnect_wifi(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    esp_err_t result =
        wifi_service_disconnect();

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi disconnect",
            result
        );

        return;
    }

    ui_set_wifi_message(
        "Disconnecting...",
        false
    );
}

/* =====================================================
 * RECONNECT SAVED WIFI
 * ===================================================== */

static void app_reconnect_wifi(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    wifi_service_status_t status = {0};

    esp_err_t result =
        wifi_service_get_status(
            &status
        );

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi status",
            result
        );

        return;
    }

    if (!status.enabled) {

        ui_set_wifi_message(
            "Turn on Wi-Fi first",
            true
        );

        return;
    }

    if (!status.credentials_saved) {

        ui_set_wifi_message(
            "No saved network",
            true
        );

        return;
    }

    result =
        wifi_service_reconnect();

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi reconnect",
            result
        );

        return;
    }

    ui_set_wifi_message(
        "Reconnecting...",
        false
    );
}

/* =====================================================
 * FORGET SAVED WIFI
 * ===================================================== */

static void app_forget_wifi(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    esp_err_t result =
        wifi_service_forget_network();

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Forget network",
            result
        );

        return;
    }

    s_wifi_network_selected =
        false;

    memset(
        &s_selected_wifi_network,

        0,

        sizeof(s_selected_wifi_network)
    );

    ui_clear_wifi_password();

    ui_set_wifi_message(
        "Removing saved network...",
        false
    );
}

/* =====================================================
 * INTERNET CONNECTIVITY CHECK
 * ===================================================== */

static void app_check_wifi_internet(void)
{
    if (!app_wifi_ready()) {

        return;
    }

    wifi_service_status_t status = {0};

    esp_err_t result =
        wifi_service_get_status(
            &status
        );

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Wi-Fi status",
            result
        );

        return;
    }

    if (!status.connected) {

        ui_set_wifi_message(
            "Connect to Wi-Fi first",
            true
        );

        return;
    }

    result =
        wifi_service_check_internet();

    if (result != ESP_OK) {

        app_wifi_request_error(
            "Internet check",
            result
        );

        return;
    }

    ui_set_wifi_message(
        "Checking internet...",
        false
    );
}

/* =====================================================
 * SHOW CURRENT SCREEN
 * ===================================================== */

static bool app_ota_wifi_connected(void)
{
    wifi_service_status_t status = {0};
    return atomic_load(&s_wifi_initialized) &&
        wifi_service_get_status(&status) == ESP_OK &&
        status.enabled && status.connected &&
        status.state == WIFI_SERVICE_STATE_CONNECTED &&
        !status.scanning && status.ip_address[0] != '\0';
}

/* Service and UI enums have different numeric ordering. */
static ui_ota_state_t app_ota_ui_state(ota_service_state_t state)
{
    switch (state) {
        case OTA_SERVICE_CHECKING: return UI_OTA_STATE_CHECKING;
        case OTA_SERVICE_UPDATE_AVAILABLE: return UI_OTA_STATE_UPDATE_AVAILABLE;
        case OTA_SERVICE_UP_TO_DATE: return UI_OTA_STATE_UP_TO_DATE;
        case OTA_SERVICE_CONNECTING: return UI_OTA_STATE_CONNECTING;
        case OTA_SERVICE_DOWNLOADING: return UI_OTA_STATE_DOWNLOADING;
        case OTA_SERVICE_VERIFYING: return UI_OTA_STATE_VERIFYING;
        case OTA_SERVICE_SUCCESS: return UI_OTA_STATE_SUCCESS;
        case OTA_SERVICE_FAILED: return UI_OTA_STATE_FAILED;
        case OTA_SERVICE_IDLE:
        default: return UI_OTA_STATE_IDLE;
    }
}

/* All LVGL updates and OTA session transitions run on the GUI task. */
static void app_update_ota(void)
{
    ota_service_status_t status = {0};
    if (ota_service_get_status(&status) != ESP_OK) return;

    /* Release the session after checking (including no-update results) or
       a failed download. Successful installation keeps navigation locked
       until the OTA worker reboots the device. */
    if (s_ota_session && !status.running && status.state != OTA_SERVICE_SUCCESS) {
        if (s_voice_queue != NULL) xQueueReset(s_voice_queue);
        app_resume_voice();
        s_ota_session = false;
        app_log_memory("OTA operation ended; voice resume requested");
    }

    ui_ota_status_t ui_status = {
        .wifi_connected = app_ota_wifi_connected(),
        .running = status.running || s_ota_session,
        .failed = status.state == OTA_SERVICE_FAILED,
        .completed = status.state == OTA_SERVICE_SUCCESS,
        .update_available = status.update_available &&
            status.state == OTA_SERVICE_UPDATE_AVAILABLE &&
            s_ota_boot_allowed && s_ota_initialized,
        .state = app_ota_ui_state(status.state),
        .progress = status.progress,
        .bytes_downloaded = status.bytes_downloaded,
        .total_bytes = status.total_bytes,
        .message = status.message
    };
    snprintf(ui_status.current_version, sizeof(ui_status.current_version),
        "%s", status.current_version);
    snprintf(ui_status.latest_version, sizeof(ui_status.latest_version),
        "%s", status.latest_version);
    snprintf(ui_status.release_notes, sizeof(ui_status.release_notes),
        "%s", status.release_notes);

    if (!s_ota_initialized || !s_ota_boot_allowed) {
        ui_status.state = UI_OTA_STATE_FAILED;
        ui_status.failed = true;
        ui_status.message = !s_ota_initialized ?
            "OTA initialization failed" : "Current firmware not validated";
        /* Show the embedded version even if OTA initialization failed. */
        if (ui_status.current_version[0] == '\0') {
            (void)ota_service_get_current_version(ui_status.current_version,
                sizeof(ui_status.current_version));
        }
    } else if (!ui_status.wifi_connected && !ui_status.running) {
        ui_status.message = "Connect to Wi-Fi first";
    }

    /* ui_set_ota_status copies label text synchronously. No stack pointers
       are retained by the UI. */
    ui_set_ota_status(&ui_status);
}

/* Common checks for both HTTPS operations. Do not require the optional
 * HTTP connectivity test to have passed: the HTTPS request itself tests
 * whether GitHub can be reached. */
static bool app_ota_can_start(void)
{
    if (s_ota_session || ota_service_is_running()) return false;
    if (!s_ota_initialized || !s_ota_boot_allowed) {
        ui_set_ota_message("OTA unavailable: firmware not validated", true);
        return false;
    }
    if (!ble_service_radio_idle()) {
        ui_set_ota_message("Turn Bluetooth OFF first", true);
        return false;
    }
    if (atomic_load(&s_audio_busy)) {
        ui_set_ota_message("Wait for speaker to finish", true);
        return false;
    }
    wifi_service_status_t wifi = {0};
    if (!atomic_load(&s_wifi_initialized) ||
        wifi_service_get_status(&wifi) != ESP_OK ||
        !wifi.enabled || !wifi.connected || wifi.scanning ||
        wifi.state != WIFI_SERVICE_STATE_CONNECTED ||
        wifi.ip_address[0] == '\0') {
        ui_set_ota_message("Connect to Wi-Fi first", true);
        return false;
    }
    if (wifi.internet_state == WIFI_SERVICE_INTERNET_CHECKING) {
        ui_set_ota_message("Wait for internet check to finish", true);
        return false;
    }
    return true;
}

/* Only deliberate touch events can enter this function. The OTA service
 * creates its worker task; the GUI never performs network/flash I/O. */
static void app_begin_ota_operation(bool install)
{
    if (!app_ota_can_start()) return;
    if (install && !ota_service_is_update_available()) {
        ui_set_ota_message("Check for a newer firmware first", true);
        return;
    }

    s_ota_session = true;
    app_pause_voice();
    if (s_voice_queue != NULL) xQueueReset(s_voice_queue);
    app_log_memory(install ? "Before OTA install" : "Before GitHub check");

    esp_err_t err = install ? ota_service_install_update() :
        ota_service_check_for_update();
    if (err != ESP_OK) {
        s_ota_session = false;
        if (s_voice_queue != NULL) xQueueReset(s_voice_queue);
        app_resume_voice();
        app_update_ota();
        char text[96];
        snprintf(text, sizeof(text), "Cannot %s: %s",
            install ? "install" : "check", esp_err_to_name(err));
        ui_set_ota_message(text, true);
        ESP_LOGW(TAG, "%s", text);
        return;
    }
    app_update_ota();
}

static void app_check_ota(void)
{
    app_begin_ota_operation(false);
}

static void app_start_ota(void)
{
    app_begin_ota_operation(true);
}

static void app_show_current_screen(void)
{
    switch (s_current_state) {

        case APP_STATE_HOME:

            ui_show_home();

            break;

        case APP_STATE_SENSOR_MENU:

            ui_show_menu();

            break;

        case APP_STATE_SENSOR_MENU_PAGE_2:

            ui_show_menu_page_2();

            break;

        case APP_STATE_QMI:

            ui_show_qmi();

            break;

        case APP_STATE_BMP:

            ui_show_bmp();

            break;

        case APP_STATE_MAX:

            ui_show_max();

            break;

        case APP_STATE_BLUETOOTH:

            ui_show_bluetooth();

            app_update_bluetooth();

            break;

        case APP_STATE_WIFI:

            ui_show_wifi();

            app_update_wifi();

            break;

        case APP_STATE_WIFI_SCAN:

            ui_show_wifi_scan();

            break;

        case APP_STATE_WIFI_PASSWORD:

            if (s_wifi_network_selected) {

                ui_show_wifi_password(
                    s_selected_wifi_network.ssid
                );

            } else {

                app_set_state(
                    APP_STATE_WIFI_SCAN
                );
            }

            break;

        case APP_STATE_OTA:
            ui_show_ota();
            app_update_ota();
            break;


        default:

            ESP_LOGW(
                TAG,
                "Unknown screen"
            );

            break;
    }
}

/* =====================================================
 * CHANGE APPLICATION STATE
 * ===================================================== */

static void app_set_state(app_state_t new_state)
{
    if (s_current_state == new_state) {

        return;
    }

    ESP_LOGI(
        TAG,

        "State change: %d -> %d",

        (int)s_current_state,

        (int)new_state
    );

    s_current_state =
        new_state;

    app_show_current_screen();
}

/* =====================================================
 * BACK NAVIGATION
 * ===================================================== */

static void app_handle_back(void)
{
    switch (s_current_state) {

        case APP_STATE_HOME:

            break;

        case APP_STATE_SENSOR_MENU:

            app_set_state(
                APP_STATE_HOME
            );

            break;

        case APP_STATE_SENSOR_MENU_PAGE_2:

            app_set_state(
                APP_STATE_SENSOR_MENU
            );

            break;

        case APP_STATE_QMI:

        case APP_STATE_BMP:

        case APP_STATE_MAX:

        case APP_STATE_BLUETOOTH:

            app_set_state(
                APP_STATE_SENSOR_MENU
            );

            break;

        case APP_STATE_WIFI:

            app_set_state(
                APP_STATE_SENSOR_MENU_PAGE_2
            );

            break;

        case APP_STATE_WIFI_SCAN:

            s_wifi_network_selected =
                false;

            app_set_state(
                APP_STATE_WIFI
            );

            break;

        case APP_STATE_WIFI_PASSWORD:

            ui_clear_wifi_password();

            s_wifi_network_selected =
                false;

            memset(
                &s_selected_wifi_network,

                0,

                sizeof(s_selected_wifi_network)
            );

            app_set_state(
                APP_STATE_WIFI_SCAN
            );

            break;

        case APP_STATE_OTA:
            app_set_state(APP_STATE_SENSOR_MENU_PAGE_2);
            break;


        default:

            break;
    }
}

/* =====================================================
 * COMMON TOUCH AND VOICE NAVIGATION
 * ===================================================== */

static void app_handle_navigation(ui_event_t event)
{
    /* While OTA is active, no navigation or radio control is accepted. */
    if (s_ota_session || ota_service_is_running()) return;
    switch (event) {

        case UI_EVENT_START:

            if (
                s_current_state ==
                APP_STATE_HOME
            ) {

                app_set_state(
                    APP_STATE_SENSOR_MENU
                );

                app_request_voice(
                    APP_VOICE_STARTED
                );
            }

            break;

        case UI_EVENT_SWIPE_LEFT:

            if (
                s_current_state ==
                APP_STATE_SENSOR_MENU
            ) {

                app_set_state(
                    APP_STATE_SENSOR_MENU_PAGE_2
                );
            }

            break;

        case UI_EVENT_SWIPE_RIGHT:

            if (
                s_current_state ==
                APP_STATE_SENSOR_MENU_PAGE_2
            ) {

                app_set_state(
                    APP_STATE_SENSOR_MENU
                );
            }

            break;

        case UI_EVENT_QMI:

            if (
                s_current_state ==
                APP_STATE_SENSOR_MENU
            ) {

                app_set_state(
                    APP_STATE_QMI
                );

                app_request_voice(
                    APP_VOICE_QMI
                );
            }

            break;

        case UI_EVENT_BMP:

            if (
                s_current_state ==
                APP_STATE_SENSOR_MENU
            ) {

                app_set_state(
                    APP_STATE_BMP
                );

                app_request_voice(
                    APP_VOICE_BMP
                );
            }

            break;

        case UI_EVENT_MAX:

            if (
                s_current_state ==
                APP_STATE_SENSOR_MENU
            ) {

                app_set_state(
                    APP_STATE_MAX
                );

                app_request_voice(
                    APP_VOICE_MAX
                );
            }

            break;

        case UI_EVENT_BLUETOOTH:

            if (
                s_current_state ==
                    APP_STATE_SENSOR_MENU ||

                s_current_state ==
                    APP_STATE_SENSOR_MENU_PAGE_2
            ) {

                app_set_state(
                    APP_STATE_BLUETOOTH
                );

                ESP_LOGI(
                    TAG,
                    "Bluetooth screen opened"
                );
            }

            break;

        case UI_EVENT_BLUETOOTH_ON:

            if (
                s_current_state ==
                APP_STATE_BLUETOOTH
            ) {

                app_set_bluetooth_enabled(
                    true
                );
            }

            break;

        case UI_EVENT_BLUETOOTH_OFF:

            if (
                s_current_state ==
                APP_STATE_BLUETOOTH
            ) {

                app_set_bluetooth_enabled(
                    false
                );
            }

            break;

        case UI_EVENT_WIFI:

            if (
                s_current_state ==
                    APP_STATE_SENSOR_MENU ||

                s_current_state ==
                    APP_STATE_SENSOR_MENU_PAGE_2
            ) {

                app_set_state(
                    APP_STATE_WIFI
                );

                ESP_LOGI(
                    TAG,
                    "Wi-Fi screen opened"
                );
            }

            break;

        case UI_EVENT_WIFI_ON:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_set_wifi_enabled(
                    true
                );
            }

            break;

        case UI_EVENT_WIFI_OFF:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_set_wifi_enabled(
                    false
                );
            }

            break;

        case UI_EVENT_WIFI_SCAN:

            if (
                s_current_state ==
                    APP_STATE_WIFI ||

                s_current_state ==
                    APP_STATE_WIFI_SCAN
            ) {

                app_start_wifi_scan();
            }

            break;

        case UI_EVENT_WIFI_NETWORK_SELECTED:

            if (
                s_current_state ==
                APP_STATE_WIFI_SCAN
            ) {

                app_select_wifi_network();
            }

            break;

        case UI_EVENT_WIFI_CONNECT:

            if (
                s_current_state ==
                APP_STATE_WIFI_PASSWORD
            ) {

                app_submit_wifi_password();
            }

            break;

        case UI_EVENT_WIFI_DISCONNECT:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_disconnect_wifi();
            }

            break;

        case UI_EVENT_WIFI_RECONNECT:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_reconnect_wifi();
            }

            break;

        case UI_EVENT_WIFI_FORGET:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_forget_wifi();
            }

            break;

        case UI_EVENT_WIFI_CHECK_INTERNET:

            if (
                s_current_state ==
                APP_STATE_WIFI
            ) {

                app_check_wifi_internet();
            }

            break;

        case UI_EVENT_OTA:
            if (s_current_state == APP_STATE_SENSOR_MENU_PAGE_2) {
                app_set_state(APP_STATE_OTA);
            }
            break;

        case UI_EVENT_OTA_CHECK:
            if (s_current_state == APP_STATE_OTA) app_check_ota();
            break;

        case UI_EVENT_OTA_START:
            if (s_current_state == APP_STATE_OTA) app_start_ota();
            break;

        case UI_EVENT_BACK:

            app_handle_back();

            break;

        default:

            ESP_LOGW(
                TAG,

                "Unknown navigation event: %d",

                (int)event
            );

            break;
    }
}

/* =====================================================
 * TOUCHSCREEN CALLBACK
 * ===================================================== */

static void app_ui_event_handler(
    ui_event_t event,
    void *user_data)
{
    (void)user_data;

    if (!atomic_load(&s_startup_complete)) {

        return;
    }

    ESP_LOGI(
        TAG,

        "TOUCHSCREEN EVENT: %d",

        (int)event
    );

    app_handle_navigation(
        event
    );
}

/* =====================================================
 * VOICE RECOGNITION CALLBACK
 * ===================================================== */

static void app_voice_command_callback(
    voice_command_t command,
    void *user_data)
{
    (void)user_data;

    if (
        !atomic_load(&s_startup_complete) ||
        s_voice_queue == NULL
    ) {

        return;
    }

    if (
        atomic_load(&s_audio_busy) ||
        ota_service_is_running() ||
        voice_recognition_is_paused()
    ) {

        return;
    }

    if (
        xQueueSend(
            s_voice_queue,

            &command,

            0
        ) != pdTRUE
    ) {

        ESP_LOGW(
            TAG,
            "Voice queue busy"
        );
    }
}

/* =====================================================
 * HANDLE VOICE COMMAND IN GUI TASK
 * ===================================================== */

static void app_handle_voice_command(
    voice_command_t command)
{
    /* OTA screen accepts deliberate touchscreen actions only. */
    if (s_current_state == APP_STATE_OTA || s_ota_session) return;
    if (
        atomic_load(&s_audio_busy) ||
        voice_recognition_is_paused()
    ) {

        return;
    }

    /*
     * Avoid accidental navigation while
     * entering a Wi-Fi password.
     */

    if (
        s_current_state ==
        APP_STATE_WIFI_PASSWORD
    ) {

        return;
    }

    ESP_LOGI(
        TAG,

        "VOICE EVENT: %d",

        (int)command
    );

    switch (command) {

        case VOICE_COMMAND_START:

            app_handle_navigation(
                UI_EVENT_START
            );

            break;

        case VOICE_COMMAND_QMI:

            app_handle_navigation(
                UI_EVENT_QMI
            );

            break;

        case VOICE_COMMAND_MAX:

            app_handle_navigation(
                UI_EVENT_MAX
            );

            break;

        case VOICE_COMMAND_BMP:

            app_handle_navigation(
                UI_EVENT_BMP
            );

            break;

        case VOICE_COMMAND_BACK:

            app_handle_navigation(
                UI_EVENT_BACK
            );

            break;

        case VOICE_COMMAND_BLUETOOTH:

            app_handle_navigation(
                UI_EVENT_BLUETOOTH
            );

            break;

        case VOICE_COMMAND_WIFI:

            app_handle_navigation(
                UI_EVENT_WIFI
            );

            break;

        default:

            ESP_LOGW(
                TAG,

                "Invalid voice command: %d",

                (int)command
            );

            break;
    }
}

/* =====================================================
 * QMI8658 SENSOR UPDATE
 * ===================================================== */

static void app_update_qmi(
    const sensor_snapshot_t *snapshot)
{
    if (
        snapshot == NULL ||
        snapshot->qmi_status != SENSOR_STATUS_OK
    ) {

        ui_set_qmi_values(
            false,

            0.0f,
            0.0f,
            0.0f,

            0.0f,
            0.0f,
            0.0f
        );

        return;
    }

    ui_set_qmi_values(
        true,

        snapshot->qmi.accel.x,

        snapshot->qmi.accel.y,

        snapshot->qmi.accel.z,

        snapshot->qmi.gyro.x,

        snapshot->qmi.gyro.y,

        snapshot->qmi.gyro.z
    );
}

/* =====================================================
 * BMP280 SENSOR UPDATE
 * ===================================================== */

static void app_update_bmp(
    const sensor_snapshot_t *snapshot)
{
    if (
        snapshot == NULL ||
        snapshot->bmp_status != SENSOR_STATUS_OK
    ) {

        ui_set_bmp_values(
            false,

            0.0f,

            0.0f
        );

        return;
    }

    ui_set_bmp_values(
        true,

        snapshot->bmp.temperature_c,

        snapshot->bmp.pressure_hpa
    );
}

/* =====================================================
 * MAX OPTICAL SENSOR UPDATE
 * ===================================================== */

static void app_update_max(
    const sensor_snapshot_t *snapshot)
{
    if (
        snapshot == NULL ||
        snapshot->max_status != SENSOR_STATUS_OK
    ) {

        ui_set_max_values(
            false,

            0,

            0
        );

        return;
    }

    ui_set_max_values(
        true,

        snapshot->max.red,

        snapshot->max.ir
    );
}

/* =====================================================
 * REFRESH SENSOR SCREEN
 * ===================================================== */

static void app_refresh_sensor_screen(void)
{
    if (
        s_current_state != APP_STATE_QMI &&

        s_current_state != APP_STATE_BMP &&

        s_current_state != APP_STATE_MAX
    ) {

        return;
    }

    sensor_snapshot_t snapshot = {0};

    const sensor_snapshot_t *data = NULL;

    if (
        atomic_load(&s_sensor_initialized) &&

        sensor_service_get_snapshot(
            &snapshot
        )
    ) {

        data = &snapshot;
    }

    switch (s_current_state) {

        case APP_STATE_QMI:

            app_update_qmi(data);

            break;

        case APP_STATE_BMP:

            app_update_bmp(data);

            break;

        case APP_STATE_MAX:

            app_update_max(data);

            break;

        default:

            break;
    }
}

/* =====================================================
 * REFRESH ACTIVE SCREEN
 * ===================================================== */

static void app_refresh_current_screen(void)
{
    switch (s_current_state) {

        case APP_STATE_QMI:

        case APP_STATE_BMP:

        case APP_STATE_MAX:

            app_refresh_sensor_screen();

            break;

        case APP_STATE_BLUETOOTH:

            app_update_bluetooth();

            break;

        case APP_STATE_WIFI:

        case APP_STATE_WIFI_SCAN:

            app_update_wifi();

            break;

        case APP_STATE_OTA:
            app_update_ota();
            break;


        default:

            break;
    }
}

/* =====================================================
 * GUI TASK - CORE 0
 * ===================================================== */

static void app_gui_task(void *arg)
{
    (void)arg;

    TickType_t last_refresh =
        xTaskGetTickCount();

    const TickType_t refresh_ticks =
        pdMS_TO_TICKS(
            APP_SENSOR_REFRESH_MS
        );

    ESP_LOGI(
        TAG,

        "GUI task started on Core %d",

        xPortGetCoreID()
    );

    while (true) {

        if (atomic_load(&s_startup_complete)) {

            voice_command_t command;

            if (s_voice_queue != NULL) {

                if (
                    xQueueReceive(
                        s_voice_queue,

                        &command,

                        0
                    ) == pdTRUE
                ) {

                    app_handle_voice_command(
                        command
                    );
                }
            }

            TickType_t now =
                xTaskGetTickCount();

            if (
                (now - last_refresh) >=
                refresh_ticks
            ) {

                last_refresh =
                    now;

                app_refresh_current_screen();
            }
        }

        display_handler();
        atomic_fetch_add(&s_gui_heartbeat, 1);

        vTaskDelay(
            pdMS_TO_TICKS(
                APP_GUI_PERIOD_MS
            )
        );
    }
}

/* =====================================================
 * APPLICATION INITIALIZATION
 * ===================================================== */

/* Validate the new app only when the bootloader marks it pending verification.
 * Optional external BMP/MAX sensors are not required for this board. */
static bool app_validate_ota_boot(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL) return false;
    esp_ota_img_states_t state;
    esp_err_t err = esp_ota_get_state_partition(running, &state);
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGI(TAG, "Initial boot: no OTA image state recorded");
        return true;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Cannot read OTA state: %s", esp_err_to_name(err));
        return false;
    }
    if (state != ESP_OTA_IMG_PENDING_VERIFY) {
        return state == ESP_OTA_IMG_VALID || state == ESP_OTA_IMG_UNDEFINED;
    }

    ESP_LOGI(TAG, "New OTA firmware: checking startup health");
    TickType_t started = xTaskGetTickCount();
    unsigned int initial_heartbeat = atomic_load(&s_gui_heartbeat);
    bool healthy = false;
    do {
        sensor_snapshot_t snapshot = {0};
        healthy = s_ota_initialized &&
            atomic_load(&s_sensor_initialized) &&
            sensor_service_get_snapshot(&snapshot) &&
            snapshot.qmi_status == SENSOR_STATUS_OK &&
            atomic_load(&s_wifi_initialized) &&
            s_audio_queue != NULL && s_voice_queue != NULL &&
            atomic_load(&s_voice_started) && voice_recognition_is_ready() &&
            atomic_load(&s_gui_heartbeat) != initial_heartbeat;
        if (healthy) break;
        vTaskDelay(pdMS_TO_TICKS(OTA_BOOT_CHECK_PERIOD_MS));
    } while ((xTaskGetTickCount() - started) <
             pdMS_TO_TICKS(OTA_BOOT_CHECK_TIMEOUT_MS));

    if (healthy) {
        err = ota_service_confirm_boot();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "OTA startup health verified; firmware accepted");
            return true;
        }
        ESP_LOGE(TAG, "OTA confirmation failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGE(TAG, "OTA startup health check failed");
    }
    err = ota_service_rollback();
    /* A successful rollback reboots and does not return. */
    ESP_LOGE(TAG, "Rollback did not reboot: %s; new OTA blocked", esp_err_to_name(err));
    return false;
}

void app_init(void)
{
    ESP_LOGI(
        TAG,
        "========================================"
    );

    ESP_LOGI(
        TAG,
        "Starting NEXUS Sensor Hub"
    );

    ESP_LOGI(
        TAG,
        "Memory-priority startup enabled"
    );

    ESP_LOGI(
        TAG,
        "Lazy wireless initialization enabled"
    );

    ESP_LOGI(
        TAG,
        "========================================"
    );

    atomic_store(
        &s_ble_initialized,
        false
    );

    atomic_store(
        &s_wifi_initialized,
        false
    );

    atomic_store(
        &s_voice_started,
        false
    );

    atomic_store(
        &s_audio_busy,
        false
    );

    atomic_store(
        &s_startup_complete,
        false
    );
    atomic_store(&s_gui_heartbeat, 0);
    s_ota_session = false;
    s_ota_boot_allowed = false;
    s_ota_initialized = false;

    atomic_store(
        &s_sensor_initialized,
        false
    );

    s_wifi_network_selected =
        false;

    memset(
        &s_selected_wifi_network,

        0,

        sizeof(s_selected_wifi_network)
    );

    app_log_memory(
        "Initial memory"
    );

    /* =================================================
     * STEP 1: BOARD INITIALIZATION
     * ================================================= */

    ESP_ERROR_CHECK(
        board_init()
    );

    i2c_master_bus_handle_t bus =
        board_get_i2c_bus();

    if (bus == NULL) {

        ESP_LOGE(
            TAG,
            "I2C bus unavailable"
        );
        const esp_partition_t *part = esp_ota_get_running_partition();
        esp_ota_img_states_t state;
        if (part && esp_ota_get_state_partition(part, &state) == ESP_OK &&
            state == ESP_OTA_IMG_PENDING_VERIFY) (void)ota_service_rollback();
        return;
    }

    app_log_memory(
        "After board init"
    );

    /* =================================================
     * STEP 2: I2C SCAN
     * ================================================= */

    esp_err_t scan_result =
        i2c_scanner_scan(bus);

    if (scan_result != ESP_OK) {

        ESP_LOGW(
            TAG,

            "I2C scan error: %s",

            esp_err_to_name(scan_result)
        );
    }

    /* =================================================
     * STEP 3: DISPLAY INITIALIZATION
     * ================================================= */

    ESP_ERROR_CHECK(
        display_init(bus)
    );

    app_log_memory(
        "After display init"
    );

    /* =================================================
     * STEP 4: UI INITIALIZATION
     * ================================================= */

    ESP_ERROR_CHECK(
        ui_init()
    );

    ui_register_event_callback(
        app_ui_event_handler,

        NULL
    );

    s_current_state =
        APP_STATE_HOME;

    app_show_current_screen();

    app_log_memory(
        "After UI init"
    );

    /* =================================================
     * STEP 5: GUI TASK
     * ================================================= */

    BaseType_t gui_result =
        xTaskCreatePinnedToCore(

            app_gui_task,

            "app_gui_task",

            APP_GUI_TASK_STACK_SIZE,

            NULL,

            APP_GUI_TASK_PRIORITY,

            NULL,

            APP_GUI_TASK_CORE
        );

    if (gui_result != pdPASS) {

        ESP_LOGE(
            TAG,
            "CRITICAL: GUI task creation failed"
        );

        app_log_memory(
            "GUI allocation failure"
        );
        const esp_partition_t *part = esp_ota_get_running_partition();
        esp_ota_img_states_t state;
        if (part && esp_ota_get_state_partition(part, &state) == ESP_OK &&
            state == ESP_OTA_IMG_PENDING_VERIFY) (void)ota_service_rollback();
        return;
    }

    ESP_LOGI(
        TAG,
        "GUI task created successfully"
    );

    app_log_memory(
        "After GUI task creation"
    );

    vTaskDelay(
        pdMS_TO_TICKS(100)
    );

    /* =================================================
     * STEP 6: SENSOR SERVICE
     * ================================================= */

    esp_err_t sensor_result =
        sensor_service_init(bus);

    if (sensor_result == ESP_OK) {

        atomic_store(
            &s_sensor_initialized,
            true
        );

        ESP_LOGI(
            TAG,
            "Sensor service initialized"
        );

    } else {

        ESP_LOGW(
            TAG,

            "Sensor service error: %s",

            esp_err_to_name(sensor_result)
        );
    }

    app_log_memory(
        "After sensor service"
    );

    /* =================================================
     * STEP 7: VOICE QUEUE
     * ================================================= */

    s_voice_queue =
        xQueueCreate(

            APP_VOICE_QUEUE_LENGTH,

            sizeof(voice_command_t)
        );

    if (s_voice_queue == NULL) {

        ESP_LOGE(
            TAG,
            "Voice queue creation failed"
        );
    }

    /* =================================================
     * STEP 8: AUDIO QUEUE AND TASK
     * ================================================= */

    s_audio_queue =
        xQueueCreate(

            APP_AUDIO_QUEUE_LENGTH,

            sizeof(app_voice_t)
        );

    if (s_audio_queue != NULL) {

        BaseType_t audio_result =
            xTaskCreatePinnedToCore(

                app_audio_task,

                "app_audio_task",

                APP_AUDIO_TASK_STACK_SIZE,

                NULL,

                APP_AUDIO_TASK_PRIORITY,

                NULL,

                APP_AUDIO_TASK_CORE
            );

        if (audio_result != pdPASS) {

            ESP_LOGE(
                TAG,
                "Audio task creation failed"
            );

            vQueueDelete(
                s_audio_queue
            );

            s_audio_queue =
                NULL;
        }

    } else {

        ESP_LOGE(
            TAG,
            "Audio queue creation failed"
        );
    }

    app_log_memory(
        "After audio task"
    );

    /* =================================================
     * STEP 9: VOICE RECOGNITION
     *
     * Reserve persistent microphone DMA before
     * enabling either wireless radio.
     * ================================================= */

    if (s_voice_queue != NULL) {

        ESP_LOGI(
            TAG,
            "Starting offline voice recognition"
        );

        app_log_memory(
            "Before voice recognition"
        );

        esp_err_t voice_result =
            voice_recognition_start(

                app_voice_command_callback,

                NULL
            );

        if (voice_result == ESP_OK) {

            atomic_store(
                &s_voice_started,
                true
            );

            ESP_LOGI(
                TAG,
                "Voice recognition task created"
            );

            /*
             * Existing startup settling interval.
             * The current voice API does not expose
             * a dedicated readiness signal.
             */

            vTaskDelay(
                pdMS_TO_TICKS(3000)
            );

        } else {

            ESP_LOGW(
                TAG,

                "Voice recognition failed: %s",

                esp_err_to_name(voice_result)
            );
        }
    }

    app_log_memory(
        "After voice startup interval"
    );

    /* =================================================
     * STEP 10: WIFI SERVICE
     *
     * Initialize service only.
     * Wi-Fi driver starts on user request.
     * ================================================= */

    ESP_LOGI(
        TAG,
        "Initializing lightweight Wi-Fi service"
    );

    esp_err_t wifi_result =
        wifi_service_init();

    if (wifi_result == ESP_OK) {

        atomic_store(
            &s_wifi_initialized,
            true
        );

        ESP_LOGI(
            TAG,
            "Wi-Fi service ready; radio OFF"
        );

    } else {

        ESP_LOGW(
            TAG,

            "Wi-Fi initialization failed: %s",

            esp_err_to_name(wifi_result)
        );
    }

    app_log_memory(
        "After Wi-Fi service"
    );

    /* =================================================
     * STEP 11: DEFER BLUETOOTH INITIALIZATION
     *
     * Do not allocate NimBLE at boot.
     * Initialize it when the Bluetooth switch
     * is turned ON by the user.
     * ================================================= */

    atomic_store(
        &s_ble_initialized,
        false
    );

    ESP_LOGI(
        TAG,
        "Bluetooth default OFF"
    );

    ESP_LOGI(
        TAG,
        "BLE initialization deferred until ON request"
    );

    app_log_memory(
        "After deferred Bluetooth setup"
    );

    /* =================================================
     * STEP 12: ENABLE APPLICATION OPERATION
     * ================================================= */

    /* Initialize version metadata before accepting a newly booted image.
       This does not start Wi-Fi or contact GitHub. */
    esp_err_t ota_result = ota_service_init();
    s_ota_initialized = (ota_result == ESP_OK);
    if (!s_ota_initialized) {
        ESP_LOGE(TAG, "OTA initialization failed: %s", esp_err_to_name(ota_result));
    }
    s_ota_boot_allowed = app_validate_ota_boot();
    s_ota_boot_allowed = s_ota_boot_allowed && s_ota_initialized;
    ESP_LOGI(TAG, "OTA availability: %s", s_ota_boot_allowed ? "READY" : "BLOCKED");

    atomic_store(
        &s_startup_complete,
        true
    );

    ESP_LOGI(
        TAG,
        "========================================"
    );

    ESP_LOGI(
        TAG,
        "NEXUS Sensor Hub initialized"
    );

    ESP_LOGI(
        TAG,
        "GUI: READY"
    );

    ESP_LOGI(
        TAG,

        "Sensor service: %s",

        atomic_load(&s_sensor_initialized)
            ? "READY"
            : "UNAVAILABLE"
    );

    ESP_LOGI(
        TAG,

        "Voice task: %s",

        atomic_load(&s_voice_started)
            ? "CREATED"
            : "UNAVAILABLE"
    );

    ESP_LOGI(
        TAG,
        "Bluetooth: OFF - initialization deferred"
    );

    ESP_LOGI(
        TAG,

        "Wi-Fi: %s",

        atomic_load(&s_wifi_initialized)
            ? "READY - RADIO OFF"
            : "UNAVAILABLE"
    );

    ESP_LOGI(
        TAG,
        "GUI assigned to Core 0"
    );

    ESP_LOGI(
        TAG,
        "Audio assigned to Core 1"
    );

    app_log_memory(
        "Final startup memory"
    );

    ESP_LOGI(
        TAG,
        "========================================"
    );
}

/* =====================================================
 * END OF APP.C
 * ===================================================== */