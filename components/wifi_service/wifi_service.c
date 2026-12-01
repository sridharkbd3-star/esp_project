#include "wifi_service.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "esp_heap_caps.h"

#include "nvs.h"
#include "nvs_flash.h"

/* =====================================================
 * CONFIGURATION
 * ===================================================== */

#define WIFI_SERVICE_TASK_STACK_SIZE  8192
#define WIFI_TASK_PRIORITY            3
#define WIFI_TASK_CORE                0

#define WIFI_QUEUE_LENGTH             16
#define WIFI_TASK_INTERVAL_MS         200
#define WIFI_RECONNECT_DELAY_MS       3000
#define WIFI_CONNECT_TIMEOUT_MS       20000
#define WIFI_SCAN_TIMEOUT_MS          15000

#define WIFI_NVS_NAMESPACE            "wifi_service"
#define WIFI_NVS_KEY                  "credentials"

static const char *TAG = "WIFI_SERVICE";

/* =====================================================
 * INTERNAL COMMANDS
 * ===================================================== */

typedef enum
{
    WIFI_CMD_ENABLE = 0,
    WIFI_CMD_DISABLE,
    WIFI_CMD_SCAN,
    WIFI_CMD_CONNECT,
    WIFI_CMD_DISCONNECT,
    WIFI_CMD_RECONNECT,
    WIFI_CMD_FORGET,
    WIFI_CMD_CHECK_INTERNET

} wifi_command_type_t;

typedef struct
{
    wifi_command_type_t type;

    char ssid[WIFI_SERVICE_SSID_SIZE];
    char password[WIFI_SERVICE_PASSWORD_SIZE];

    bool save_credentials;

} wifi_command_t;

typedef struct
{
    char ssid[WIFI_SERVICE_SSID_SIZE];
    char password[WIFI_SERVICE_PASSWORD_SIZE];

} wifi_credentials_t;

/* =====================================================
 * GLOBAL VARIABLES
 * ===================================================== */

static wifi_service_status_t s_status;

static wifi_service_network_t
    s_networks[WIFI_SERVICE_MAX_NETWORKS];

static wifi_ap_record_t
    s_scan_records[WIFI_SERVICE_MAX_NETWORKS];

static wifi_service_network_t
    s_scan_results[WIFI_SERVICE_MAX_NETWORKS];

static wifi_credentials_t s_saved_credentials;
static wifi_credentials_t s_current_credentials;

static QueueHandle_t s_command_queue = NULL;
static SemaphoreHandle_t s_mutex = NULL;
static TaskHandle_t s_wifi_task = NULL;

static esp_netif_t *s_sta_netif = NULL;

static esp_event_handler_instance_t s_wifi_handler;
static esp_event_handler_instance_t s_ip_handler;

static bool s_wifi_handler_registered = false;
static bool s_ip_handler_registered = false;

static bool s_driver_initialized = false;
static bool s_driver_started = false;
static atomic_bool s_radio_owned = false;
static atomic_uint s_pending_commands = 0;

/* Only true once worker has completed all queued operations and released radio. */
bool wifi_service_radio_idle(void)
{
    return atomic_load(&s_pending_commands) == 0 &&
           !atomic_load(&s_radio_owned);
}

static bool s_save_on_connect = false;
static bool s_auto_reconnect = false;
static bool s_retry_pending = false;
static bool s_save_pending = false;
static bool s_internet_pending = false;
static bool s_waiting_disconnect = false;

static TickType_t s_retry_time = 0;
static TickType_t s_connect_time = 0;
static TickType_t s_scan_time = 0;

static uint32_t s_connection_generation = 0;

/* =====================================================
 * MUTEX HELPERS
 * ===================================================== */

static void wifi_lock(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
}

static void wifi_unlock(void)
{
    xSemaphoreGive(s_mutex);
}

/* =====================================================
 * MEMORY DIAGNOSTICS
 * ===================================================== */

static void wifi_log_memory(const char *stage)
{
    ESP_LOGI(
        TAG,
        "%s | Internal: %u | Largest internal: %u "
        "| DMA: %u | PSRAM: %u",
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
 * CLEAR SENSITIVE BUFFER
 * ===================================================== */

static void wifi_clear_buffer(void *buffer, size_t size)
{
    volatile unsigned char *ptr = buffer;

    while (size > 0)
    {
        *ptr++ = 0;
        size--;
    }
}

/* =====================================================
 * VALIDATE WIFI CREDENTIALS
 * ===================================================== */

static bool wifi_credentials_valid(
    const char *ssid,
    const char *password
)
{
    if (ssid == NULL || password == NULL)
    {
        return false;
    }

    size_t ssid_length = strlen(ssid);
    size_t password_length = strlen(password);

    if (ssid_length == 0 || ssid_length > 32)
    {
        return false;
    }

    if (password_length == 0)
    {
        return true;
    }

    if (password_length < 8 || password_length > 64)
    {
        return false;
    }

    if (password_length == 64)
    {
        for (size_t i = 0; i < 64; i++)
        {
            if (!isxdigit((unsigned char)password[i]))
            {
                return false;
            }
        }
    }

    return true;
}

/* =====================================================
 * CLEAR CONNECTION INFORMATION
 *
 * Must be called with mutex locked.
 * ===================================================== */

static void wifi_clear_connection_info(void)
{
    s_status.connected = false;

    s_status.ip_address[0] = '\0';
    s_status.gateway[0] = '\0';
    s_status.netmask[0] = '\0';

    s_status.rssi = 0;
    s_status.channel = 0;

    s_status.internet_state =
        WIFI_SERVICE_INTERNET_UNKNOWN;

    s_connection_generation++;
}

/* =====================================================
 * SECURITY TYPE CONVERSION
 * ===================================================== */

static wifi_service_security_t wifi_convert_security(
    wifi_auth_mode_t authmode
)
{
    switch (authmode)
    {
        case WIFI_AUTH_OPEN:
            return WIFI_SERVICE_SECURITY_OPEN;

        case WIFI_AUTH_WEP:
            return WIFI_SERVICE_SECURITY_WEP;

        case WIFI_AUTH_WPA_PSK:
            return WIFI_SERVICE_SECURITY_WPA;

        case WIFI_AUTH_WPA2_PSK:
            return WIFI_SERVICE_SECURITY_WPA2;

        case WIFI_AUTH_WPA3_PSK:
            return WIFI_SERVICE_SECURITY_WPA3;

        case WIFI_AUTH_WPA_WPA2_PSK:
            return WIFI_SERVICE_SECURITY_WPA_WPA2;

        case WIFI_AUTH_WPA2_WPA3_PSK:
            return WIFI_SERVICE_SECURITY_WPA2_WPA3;

        case WIFI_AUTH_WPA2_ENTERPRISE:
            return WIFI_SERVICE_SECURITY_ENTERPRISE;

        default:
            return WIFI_SERVICE_SECURITY_UNKNOWN;
    }
}

/* =====================================================
 * LOAD SAVED WIFI CREDENTIALS
 * ===================================================== */

static esp_err_t wifi_load_credentials(void)
{
    nvs_handle_t handle;

    wifi_credentials_t credentials = {0};

    esp_err_t err = nvs_open(
        WIFI_NVS_NAMESPACE,
        NVS_READONLY,
        &handle
    );

    if (err != ESP_OK)
    {
        return err;
    }

    size_t length = sizeof(credentials);

    err = nvs_get_blob(
        handle,
        WIFI_NVS_KEY,
        &credentials,
        &length
    );

    nvs_close(handle);

    if (err != ESP_OK)
    {
        wifi_clear_buffer(
            &credentials,
            sizeof(credentials)
        );

        return err;
    }

    if (length != sizeof(credentials))
    {
        wifi_clear_buffer(
            &credentials,
            sizeof(credentials)
        );

        return ESP_ERR_INVALID_SIZE;
    }

    credentials.ssid[
        WIFI_SERVICE_SSID_SIZE - 1
    ] = '\0';

    credentials.password[
        WIFI_SERVICE_PASSWORD_SIZE - 1
    ] = '\0';

    if (!wifi_credentials_valid(
            credentials.ssid,
            credentials.password
        ))
    {
        wifi_clear_buffer(
            &credentials,
            sizeof(credentials)
        );

        return ESP_ERR_INVALID_ARG;
    }

    wifi_lock();

    s_saved_credentials = credentials;
    s_status.credentials_saved = true;

    wifi_unlock();

    wifi_clear_buffer(
        &credentials,
        sizeof(credentials)
    );

    ESP_LOGI(TAG, "Saved Wi-Fi credentials loaded");

    return ESP_OK;
}

/* =====================================================
 * SAVE WIFI CREDENTIALS
 * ===================================================== */

static esp_err_t wifi_save_credentials(
    const wifi_credentials_t *credentials
)
{
    nvs_handle_t handle;

    esp_err_t err = nvs_open(
        WIFI_NVS_NAMESPACE,
        NVS_READWRITE,
        &handle
    );

    if (err != ESP_OK)
    {
        return err;
    }

    err = nvs_set_blob(
        handle,
        WIFI_NVS_KEY,
        credentials,
        sizeof(*credentials)
    );

    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err == ESP_OK)
    {
        wifi_lock();

        s_saved_credentials = *credentials;
        s_status.credentials_saved = true;

        wifi_unlock();

        ESP_LOGI(TAG, "Wi-Fi credentials saved");
    }

    return err;
}

/* =====================================================
 * ERASE SAVED WIFI CREDENTIALS
 * ===================================================== */

static esp_err_t wifi_erase_credentials(void)
{
    nvs_handle_t handle;

    esp_err_t err = nvs_open(
        WIFI_NVS_NAMESPACE,
        NVS_READWRITE,
        &handle
    );

    if (err != ESP_OK)
    {
        return err;
    }

    err = nvs_erase_key(handle, WIFI_NVS_KEY);

    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        err = ESP_OK;
    }

    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }

    nvs_close(handle);

    if (err == ESP_OK)
    {
        wifi_lock();

        wifi_clear_buffer(
            &s_saved_credentials,
            sizeof(s_saved_credentials)
        );

        s_status.credentials_saved = false;

        wifi_unlock();

        ESP_LOGI(TAG, "Saved Wi-Fi network erased");
    }

    return err;
}

/* =====================================================
 * SORT NETWORKS BY SIGNAL STRENGTH
 * ===================================================== */

static int wifi_compare_rssi(
    const void *a,
    const void *b
)
{
    const wifi_service_network_t *network_a = a;
    const wifi_service_network_t *network_b = b;

    return (int)network_b->rssi -
           (int)network_a->rssi;
}

/* =====================================================
 * SCAN FAILURE HANDLING
 * ===================================================== */

static void wifi_scan_failed(void)
{
    wifi_lock();

    if (s_status.enabled && s_status.scanning)
    {
        s_status.scanning = false;
        s_status.scan_complete = true;
        s_status.network_count = 0;

        memset(s_networks, 0, sizeof(s_networks));

        s_status.state =
            s_status.connected
            ? WIFI_SERVICE_STATE_CONNECTED
            : WIFI_SERVICE_STATE_ERROR;
    }

    wifi_unlock();
}

/* =====================================================
 * PROCESS WIFI SCAN RESULTS
 * ===================================================== */

static void wifi_process_scan_results(void)
{
    wifi_lock();

    bool accept_results =
        s_status.enabled &&
        s_status.scanning;

    wifi_unlock();

    if (!accept_results)
    {
        esp_wifi_clear_ap_list();
        return;
    }

    memset(
        s_scan_records,
        0,
        sizeof(s_scan_records)
    );

    memset(
        s_scan_results,
        0,
        sizeof(s_scan_results)
    );

    uint16_t count = WIFI_SERVICE_MAX_NETWORKS;

    esp_err_t err = esp_wifi_scan_get_ap_records(
        &count,
        s_scan_records
    );

    if (err != ESP_OK)
    {
        esp_wifi_clear_ap_list();

        wifi_scan_failed();

        ESP_LOGE(
            TAG,
            "Scan result error: %s",
            esp_err_to_name(err)
        );

        return;
    }

    size_t valid_count = 0;

    for (uint16_t i = 0; i < count; i++)
    {
        if (s_scan_records[i].ssid[0] == '\0')
        {
            continue;
        }

        bool duplicate = false;

        for (size_t j = 0; j < valid_count; j++)
        {
            if (strncmp(
                    s_scan_results[j].ssid,
                    (const char *)s_scan_records[i].ssid,
                    32
                ) == 0)
            {
                duplicate = true;
                break;
            }
        }

        if (duplicate)
        {
            continue;
        }

        if (valid_count >= WIFI_SERVICE_MAX_NETWORKS)
        {
            break;
        }

        wifi_service_network_t *network =
            &s_scan_results[valid_count];

        memcpy(
            network->ssid,
            s_scan_records[i].ssid,
            32
        );

        network->ssid[32] = '\0';

        memcpy(
            network->bssid,
            s_scan_records[i].bssid,
            sizeof(network->bssid)
        );

        network->rssi =
            s_scan_records[i].rssi;

        network->channel =
            s_scan_records[i].primary;

        network->security = wifi_convert_security(
            s_scan_records[i].authmode
        );

        network->password_required =
            s_scan_records[i].authmode != WIFI_AUTH_OPEN;

        valid_count++;
    }

    qsort(
        s_scan_results,
        valid_count,
        sizeof(s_scan_results[0]),
        wifi_compare_rssi
    );

    wifi_lock();

    if (s_status.enabled && s_status.scanning)
    {
        memset(s_networks, 0, sizeof(s_networks));

        memcpy(
            s_networks,
            s_scan_results,
            valid_count * sizeof(s_scan_results[0])
        );

        s_status.network_count =
            (uint16_t)valid_count;

        s_status.scanning = false;
        s_status.scan_complete = true;

        s_status.state =
            s_status.connected
            ? WIFI_SERVICE_STATE_CONNECTED
            : WIFI_SERVICE_STATE_IDLE;
    }

    wifi_unlock();

    ESP_LOGI(
        TAG,
        "Scan completed: %u networks",
        (unsigned int)valid_count
    );

    wifi_log_memory("After Wi-Fi scan");
}

/* =====================================================
 * SCHEDULE AUTOMATIC RECONNECTION
 *
 * Must be called with mutex locked.
 * ===================================================== */

static void wifi_schedule_retry(void)
{
    if (
        s_status.enabled &&
        s_auto_reconnect &&
        s_current_credentials.ssid[0] != '\0' &&
        s_status.retry_count < WIFI_SERVICE_MAX_RETRIES
    )
    {
        s_retry_pending = true;

        s_retry_time =
            xTaskGetTickCount() +
            pdMS_TO_TICKS(WIFI_RECONNECT_DELAY_MS);
    }
    else
    {
        s_retry_pending = false;
    }
}

/* =====================================================
 * WIFI EVENT HANDLER
 * ===================================================== */

static void wifi_event_handler(
    void *arg,
    esp_event_base_t event_base,
    int32_t event_id,
    void *event_data
)
{
    (void)arg;

    if (event_base == WIFI_EVENT)
    {
        switch (event_id)
        {
            case WIFI_EVENT_STA_START:

                ESP_LOGI(
                    TAG,
                    "Wi-Fi station started"
                );

                break;

            case WIFI_EVENT_STA_STOP:

                wifi_lock();

                if (!s_status.enabled)
                {
                    wifi_clear_connection_info();

                    s_status.scanning = false;
                    s_waiting_disconnect = false;

                    s_status.state =
                        WIFI_SERVICE_STATE_OFF;
                }

                wifi_unlock();

                ESP_LOGI(
                    TAG,
                    "Wi-Fi station stopped"
                );

                break;

            case WIFI_EVENT_STA_CONNECTED:

                ESP_LOGI(
                    TAG,
                    "Associated with access point"
                );

                break;

            case WIFI_EVENT_STA_DISCONNECTED:
            {
                wifi_event_sta_disconnected_t *event =
                    event_data;

                wifi_lock();

                if (!s_status.enabled)
                {
                    s_waiting_disconnect = false;

                    wifi_unlock();
                    break;
                }

                wifi_clear_connection_info();

                s_status.disconnect_reason =
                    event ? event->reason : 0;

                s_internet_pending = false;
                s_save_pending = false;

                if (s_waiting_disconnect)
                {
                    s_waiting_disconnect = false;
                }
                else if (s_status.scanning)
                {
                    s_status.state =
                        WIFI_SERVICE_STATE_SCANNING;

                    wifi_schedule_retry();
                }
                else if (s_auto_reconnect)
                {
                    s_status.state =
                        WIFI_SERVICE_STATE_DISCONNECTED;

                    wifi_schedule_retry();
                }
                else
                {
                    s_status.state =
                        WIFI_SERVICE_STATE_IDLE;
                }

                wifi_unlock();

                ESP_LOGW(
                    TAG,
                    "Wi-Fi disconnected, reason: %u",
                    event
                    ? (unsigned int)event->reason
                    : 0U
                );

                break;
            }

            case WIFI_EVENT_SCAN_DONE:
            {
                wifi_event_sta_scan_done_t *event =
                    event_data;

                if (event != NULL && event->status != 0)
                {
                    esp_wifi_clear_ap_list();

                    wifi_scan_failed();

                    ESP_LOGW(
                        TAG,
                        "Wi-Fi scan failed"
                    );
                }
                else
                {
                    wifi_process_scan_results();
                }

                break;
            }

            default:
                break;
        }
    }

    if (
        event_base == IP_EVENT &&
        event_id == IP_EVENT_STA_GOT_IP
    )
    {
        ip_event_got_ip_t *event = event_data;

        if (
            event == NULL ||
            event->esp_netif != s_sta_netif
        )
        {
            return;
        }

        wifi_ap_record_t ap_info = {0};

        bool have_ap_info =
            esp_wifi_sta_get_ap_info(
                &ap_info
            ) == ESP_OK;

        wifi_lock();

        if (
            !s_status.enabled ||
            !s_auto_reconnect ||
            s_waiting_disconnect
        )
        {
            wifi_unlock();
            return;
        }

        s_status.connected = true;

        s_status.state =
            WIFI_SERVICE_STATE_CONNECTED;

        s_status.retry_count = 0;
        s_status.disconnect_reason = 0;

        s_retry_pending = false;

        s_connection_generation++;

        snprintf(
            s_status.ip_address,
            sizeof(s_status.ip_address),
            IPSTR,
            IP2STR(&event->ip_info.ip)
        );

        snprintf(
            s_status.gateway,
            sizeof(s_status.gateway),
            IPSTR,
            IP2STR(&event->ip_info.gw)
        );

        snprintf(
            s_status.netmask,
            sizeof(s_status.netmask),
            IPSTR,
            IP2STR(&event->ip_info.netmask)
        );

        if (have_ap_info)
        {
            s_status.rssi = ap_info.rssi;
            s_status.channel = ap_info.primary;
        }

        s_status.internet_state =
            WIFI_SERVICE_INTERNET_UNKNOWN;

        if (s_save_on_connect)
        {
            s_save_pending = true;
        }

        s_internet_pending = true;

        wifi_unlock();

        ESP_LOGI(
            TAG,
            "IP acquired: " IPSTR,
            IP2STR(&event->ip_info.ip)
        );
    }

    if (
        event_base == IP_EVENT &&
        event_id == IP_EVENT_STA_LOST_IP
    )
    {
        wifi_lock();

        if (!s_status.enabled)
        {
            wifi_unlock();
            return;
        }

        wifi_clear_connection_info();

        s_save_pending = false;
        s_internet_pending = false;

        if (s_auto_reconnect)
        {
            s_status.state =
                WIFI_SERVICE_STATE_DISCONNECTED;

            wifi_schedule_retry();
        }
        else
        {
            s_status.state =
                WIFI_SERVICE_STATE_IDLE;
        }

        wifi_unlock();
    }
}

/* =====================================================
 * SET ERROR STATE
 * ===================================================== */

static void wifi_set_error(esp_err_t err)
{
    wifi_lock();

    s_status.state = WIFI_SERVICE_STATE_ERROR;

    wifi_unlock();

    ESP_LOGE(
        TAG,
        "Wi-Fi error: %s",
        esp_err_to_name(err)
    );

    wifi_log_memory("Wi-Fi error");
}

/* =====================================================
 * INITIALIZE NETWORK INFRASTRUCTURE
 *
 * Called only when Wi-Fi is requested.
 *
 * Shared TCP/IP infrastructure and event loop are
 * retained after initialization.
 * ===================================================== */

static esp_err_t wifi_prepare_network(void)
{
    esp_err_t err = esp_netif_init();

    if (
        err != ESP_OK &&
        err != ESP_ERR_INVALID_STATE
    )
    {
        return err;
    }

    err = esp_event_loop_create_default();

    if (
        err != ESP_OK &&
        err != ESP_ERR_INVALID_STATE
    )
    {
        return err;
    }

    if (s_sta_netif == NULL)
    {
        s_sta_netif =
            esp_netif_create_default_wifi_sta();

        if (s_sta_netif == NULL)
        {
            return ESP_ERR_NO_MEM;
        }
    }

    if (!s_wifi_handler_registered)
    {
        err = esp_event_handler_instance_register(
            WIFI_EVENT,
            ESP_EVENT_ANY_ID,
            wifi_event_handler,
            NULL,
            &s_wifi_handler
        );

        if (err != ESP_OK)
        {
            return err;
        }

        s_wifi_handler_registered = true;
    }

    if (!s_ip_handler_registered)
    {
        err = esp_event_handler_instance_register(
            IP_EVENT,
            ESP_EVENT_ANY_ID,
            wifi_event_handler,
            NULL,
            &s_ip_handler
        );

        if (err != ESP_OK)
        {
            return err;
        }

        s_ip_handler_registered = true;
    }

    return ESP_OK;
}

/* =====================================================
 * DEINITIALIZE WIFI DRIVER
 *
 * Do not destroy shared event loop or TCP/IP stack.
 * ===================================================== */

static esp_err_t wifi_release_driver(void)
{
    if (s_driver_started)
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (!s_driver_initialized)
    {
        return ESP_OK;
    }

    esp_err_t err = esp_wifi_deinit();

    if (
        err == ESP_OK ||
        err == ESP_ERR_WIFI_NOT_INIT
    )
    {
        s_driver_initialized = false;
        atomic_store(&s_radio_owned, false);

        ESP_LOGI(
            TAG,
            "Wi-Fi driver deinitialized"
        );

        return ESP_OK;
    }

    ESP_LOGE(
        TAG,
        "Wi-Fi deinit failed: %s",
        esp_err_to_name(err)
    );

    return err;
}

/* =====================================================
 * LAZY WIFI DRIVER INITIALIZATION
 *
 * IMPORTANT:
 * esp_wifi_init() is no longer called during boot.
 * ===================================================== */

static esp_err_t wifi_initialize_driver(void)
{
    if (s_driver_initialized)
    {
        return ESP_OK;
    }

    wifi_log_memory("Before Wi-Fi driver init");

    esp_err_t err = wifi_prepare_network();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_init_config_t config =
        WIFI_INIT_CONFIG_DEFAULT();

    atomic_store(&s_radio_owned, true);
    err = esp_wifi_init(&config);

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "Wi-Fi driver initialization failed: %s",
            esp_err_to_name(err)
        );

        /* Driver init failed; try explicit cleanup before releasing ownership. */
        esp_err_t cleanup = esp_wifi_deinit();
        if (cleanup == ESP_OK || cleanup == ESP_ERR_WIFI_NOT_INIT)
            atomic_store(&s_radio_owned, false);
        return err;
    }

    s_driver_initialized = true;

    wifi_log_memory("After Wi-Fi driver init");

    return ESP_OK;
}

/* =====================================================
 * ENABLE WIFI DRIVER
 * ===================================================== */

static esp_err_t wifi_enable_driver(void)
{
    if (s_driver_started)
    {
        return ESP_OK;
    }

    esp_err_t err = wifi_initialize_driver();

    if (err != ESP_OK)
    {
        wifi_set_error(err);
        return err;
    }

    /*
     * Keep driver credentials in RAM.
     * NVS is managed separately by this service.
     */

    err = esp_wifi_set_storage(
        WIFI_STORAGE_RAM
    );

    if (err != ESP_OK)
    {
        goto enable_failed;
    }

    err = esp_wifi_set_mode(
        WIFI_MODE_STA
    );

    if (err != ESP_OK)
    {
        goto enable_failed;
    }

    err = esp_wifi_start();

    if (err != ESP_OK)
    {
        goto enable_failed;
    }

    s_driver_started = true;

    wifi_lock();

    s_status.enabled = true;

    s_status.state =
        WIFI_SERVICE_STATE_IDLE;

    wifi_unlock();

    ESP_LOGI(TAG, "Wi-Fi enabled");

    wifi_log_memory("After Wi-Fi start");

    return ESP_OK;

enable_failed:

    wifi_release_driver();

    wifi_lock();

    s_status.enabled = false;
    s_status.state = WIFI_SERVICE_STATE_ERROR;

    wifi_unlock();

    wifi_set_error(err);

    return err;
}

/* =====================================================
 * DISABLE WIFI DRIVER
 *
 * Stop Wi-Fi and release driver memory.
 * ===================================================== */

static esp_err_t wifi_disable_driver(void)
{
    wifi_lock();

    s_status.enabled = false;

    s_auto_reconnect = false;
    s_retry_pending = false;
    s_save_pending = false;
    s_internet_pending = false;
    s_waiting_disconnect = false;

    s_status.scanning = false;
    s_status.scan_complete = false;
    s_status.network_count = 0;
    s_status.retry_count = 0;
    s_status.disconnect_reason = 0;

    wifi_clear_connection_info();

    s_status.ssid[0] = '\0';

    s_status.state =
        WIFI_SERVICE_STATE_OFF;

    memset(
        s_networks,
        0,
        sizeof(s_networks)
    );

    wifi_unlock();

    if (s_driver_started)
    {
        esp_wifi_scan_stop();
        esp_wifi_disconnect();

        esp_err_t err = esp_wifi_stop();

        if (
            err != ESP_OK &&
            err != ESP_ERR_WIFI_NOT_STARTED
        )
        {
            wifi_lock();

            s_status.enabled = true;

            s_status.state =
                WIFI_SERVICE_STATE_ERROR;

            wifi_unlock();

            wifi_set_error(err);

            return err;
        }

        s_driver_started = false;
    }

    esp_err_t err = wifi_release_driver();

    wifi_lock();

    wifi_clear_buffer(
        &s_current_credentials,
        sizeof(s_current_credentials)
    );

    s_save_on_connect = false;

    if (err != ESP_OK)
    {
        s_status.state =
            WIFI_SERVICE_STATE_ERROR;
    }

    wifi_unlock();

    if (err != ESP_OK)
    {
        return err;
    }

    ESP_LOGI(TAG, "Wi-Fi disabled");

    wifi_log_memory("After Wi-Fi deinit");

    return ESP_OK;
}

/* =====================================================
 * DISCONNECT AND WAIT FOR OLD CONNECTION EVENT
 * ===================================================== */

static esp_err_t wifi_disconnect_previous(void)
{
    wifi_lock();

    bool previous_connection =
        s_status.connected ||
        s_auto_reconnect ||
        s_status.state == WIFI_SERVICE_STATE_CONNECTING;

    s_auto_reconnect = false;
    s_retry_pending = false;
    s_save_pending = false;
    s_internet_pending = false;

    s_waiting_disconnect = previous_connection;

    wifi_clear_connection_info();

    wifi_unlock();

    if (!previous_connection || !s_driver_started)
    {
        wifi_lock();

        s_waiting_disconnect = false;

        wifi_unlock();

        return ESP_OK;
    }

    esp_err_t err = esp_wifi_disconnect();

    if (err == ESP_ERR_WIFI_NOT_CONNECT)
    {
        wifi_lock();

        s_waiting_disconnect = false;

        wifi_unlock();

        return ESP_OK;
    }

    if (err != ESP_OK)
    {
        wifi_lock();

        s_waiting_disconnect = false;

        wifi_unlock();

        return err;
    }

    for (int i = 0; i < 50; i++)
    {
        wifi_lock();

        bool waiting = s_waiting_disconnect;

        wifi_unlock();

        if (!waiting)
        {
            return ESP_OK;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    wifi_lock();

    s_waiting_disconnect = false;

    wifi_unlock();

    wifi_ap_record_t ap_info = {0};

    err = esp_wifi_sta_get_ap_info(&ap_info);

    if (err == ESP_ERR_WIFI_NOT_CONNECT)
    {
        return ESP_OK;
    }

    return ESP_ERR_TIMEOUT;
}

/* =====================================================
 * CONNECT TO WIFI NETWORK
 * ===================================================== */

static esp_err_t wifi_connect_internal(
    const char *ssid,
    const char *password,
    bool save_credentials
)
{
    if (!wifi_credentials_valid(ssid, password))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = wifi_enable_driver();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_lock();

    bool scanning = s_status.scanning;

    wifi_unlock();

    /*
     * Wait until the current scan finishes before
     * starting a new connection.
     */

    if (scanning)
    {
        return ESP_ERR_INVALID_STATE;
    }

    err = wifi_disconnect_previous();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_config_t config = {0};

    size_t ssid_length = strlen(ssid);
    size_t password_length = strlen(password);

    memcpy(
        config.sta.ssid,
        ssid,
        ssid_length
    );

    memcpy(
        config.sta.password,
        password,
        password_length
    );

    config.sta.scan_method =
        WIFI_ALL_CHANNEL_SCAN;

    config.sta.sort_method =
        WIFI_CONNECT_AP_BY_SIGNAL;

    config.sta.threshold.authmode =
        password_length == 0
        ? WIFI_AUTH_OPEN
        : WIFI_AUTH_WPA_PSK;

    config.sta.pmf_cfg.capable = true;
    config.sta.pmf_cfg.required = false;

    err = esp_wifi_set_config(
        WIFI_IF_STA,
        &config
    );

    wifi_clear_buffer(
        &config,
        sizeof(config)
    );

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_lock();

    wifi_clear_buffer(
        &s_current_credentials,
        sizeof(s_current_credentials)
    );

    snprintf(
        s_current_credentials.ssid,
        sizeof(s_current_credentials.ssid),
        "%s",
        ssid
    );

    snprintf(
        s_current_credentials.password,
        sizeof(s_current_credentials.password),
        "%s",
        password
    );

    snprintf(
        s_status.ssid,
        sizeof(s_status.ssid),
        "%s",
        ssid
    );

    s_save_on_connect = save_credentials;
    s_auto_reconnect = true;

    s_status.retry_count = 0;
    s_status.disconnect_reason = 0;

    s_status.state =
        WIFI_SERVICE_STATE_CONNECTING;

    s_connect_time = xTaskGetTickCount();

    wifi_unlock();

    err = esp_wifi_connect();

    if (err != ESP_OK)
    {
        wifi_lock();

        s_status.state =
            WIFI_SERVICE_STATE_DISCONNECTED;

        wifi_schedule_retry();

        wifi_unlock();

        return err;
    }

    ESP_LOGI(
        TAG,
        "Connecting to: %s",
        ssid
    );

    return ESP_OK;
}

/* =====================================================
 * START WIFI SCAN
 * ===================================================== */

static esp_err_t wifi_scan_internal(void)
{
    esp_err_t err = wifi_enable_driver();

    if (err != ESP_OK)
    {
        return err;
    }

    wifi_lock();

    if (
        s_status.scanning ||
        s_status.state == WIFI_SERVICE_STATE_CONNECTING
    )
    {
        wifi_unlock();

        return ESP_ERR_INVALID_STATE;
    }

    s_status.scanning = true;
    s_status.scan_complete = false;
    s_status.network_count = 0;

    s_status.state =
        WIFI_SERVICE_STATE_SCANNING;

    s_scan_time = xTaskGetTickCount();

    memset(
        s_networks,
        0,
        sizeof(s_networks)
    );

    wifi_unlock();

    wifi_scan_config_t scan_config = {0};

    scan_config.show_hidden = false;

    scan_config.scan_type =
        WIFI_SCAN_TYPE_ACTIVE;

    scan_config.scan_time.active.min = 100;
    scan_config.scan_time.active.max = 300;

    wifi_log_memory("Before Wi-Fi scan");

    err = esp_wifi_scan_start(
        &scan_config,
        false
    );

    if (err != ESP_OK)
    {
        wifi_scan_failed();

        return err;
    }

    ESP_LOGI(
        TAG,
        "Scanning nearby networks"
    );

    return ESP_OK;
}

/* =====================================================
 * MANUAL DISCONNECT
 * ===================================================== */

static esp_err_t wifi_disconnect_internal(void)
{
    if (!s_driver_started)
    {
        return ESP_OK;
    }

    wifi_lock();

    bool scanning = s_status.scanning;

    s_status.scanning = false;
    s_status.scan_complete = false;
    s_status.network_count = 0;
    s_status.retry_count = 0;

    wifi_unlock();

    if (scanning)
    {
        esp_wifi_scan_stop();
    }

    esp_err_t err = wifi_disconnect_previous();

    wifi_lock();

    s_status.ssid[0] = '\0';

    s_status.state =
        err == ESP_OK
        ? WIFI_SERVICE_STATE_IDLE
        : WIFI_SERVICE_STATE_ERROR;

    wifi_clear_buffer(
        &s_current_credentials,
        sizeof(s_current_credentials)
    );

    s_save_on_connect = false;

    wifi_unlock();

    return err;
}

/* =====================================================
 * RECONNECT USING SAVED NETWORK
 * ===================================================== */

static esp_err_t wifi_reconnect_internal(void)
{
    wifi_credentials_t credentials = {0};

    wifi_lock();

    bool saved = s_status.credentials_saved;

    if (saved)
    {
        credentials = s_saved_credentials;
    }

    wifi_unlock();

    if (
        !saved ||
        !wifi_credentials_valid(
            credentials.ssid,
            credentials.password
        )
    )
    {
        wifi_clear_buffer(
            &credentials,
            sizeof(credentials)
        );

        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t err = wifi_connect_internal(
        credentials.ssid,
        credentials.password,
        false
    );

    wifi_clear_buffer(
        &credentials,
        sizeof(credentials)
    );

    return err;
}

/* =====================================================
 * INTERNET CONNECTIVITY CHECK
 *
 * Lightweight unauthenticated HTTP probe; expect HTTP 204.
 * Runs in Wi-Fi worker task, not GUI task.
 * ===================================================== */

static void wifi_check_internet_internal(void)
{
    wifi_lock();

    if (!s_status.connected || !s_status.enabled)
    {
        s_status.internet_state = WIFI_SERVICE_INTERNET_UNKNOWN;
        wifi_unlock();
        return;
    }

    uint32_t generation = s_connection_generation;
    s_status.internet_state = WIFI_SERVICE_INTERNET_CHECKING;
    wifi_unlock();

    wifi_log_memory("Before HTTP internet check");

    esp_http_client_config_t config = {
        .url = "http://connectivitycheck.gstatic.com/generate_204",
        .method = HTTP_METHOD_GET,
        .timeout_ms = 5000,
        .disable_auto_redirect = true,
        .buffer_size = 1024,
        .buffer_size_tx = 1024
    };

    bool available = false;
    esp_http_client_handle_t client = esp_http_client_init(&config);

    if (client != NULL)
    {
        esp_err_t err = esp_http_client_perform(client);

        if (err == ESP_OK)
        {
            int status_code = esp_http_client_get_status_code(client);
            ESP_LOGI(TAG, "Internet probe HTTP status: %d", status_code);
            available = (status_code == 204);

            if (!available)
            {
                ESP_LOGW(TAG, "Unexpected response; possible captive portal");
            }
        }
        else
        {
            ESP_LOGW(TAG, "HTTP internet probe failed: %s",
                     esp_err_to_name(err));
        }

        esp_http_client_cleanup(client);
    }
    else
    {
        ESP_LOGW(TAG, "Unable to create HTTP client");
    }

    wifi_lock();

    bool current = s_status.enabled && s_status.connected &&
                   generation == s_connection_generation;

    if (current)
    {
        s_status.internet_state = available
            ? WIFI_SERVICE_INTERNET_AVAILABLE
            : WIFI_SERVICE_INTERNET_UNAVAILABLE;
    }

    wifi_unlock();

    if (current)
    {
        ESP_LOGI(TAG, "Internet check: %s",
                 available ? "AVAILABLE" : "NOT VERIFIED");
    }
    else
    {
        ESP_LOGI(TAG, "Internet check discarded: connection changed");
    }

    wifi_log_memory("After HTTP internet check");
}

/* =====================================================
 * UPDATE WIFI SIGNAL STRENGTH
 * ===================================================== */

static void wifi_update_signal_strength(void)
{
    if (!s_driver_started)
    {
        return;
    }

    wifi_lock();

    bool connected = s_status.connected;

    wifi_unlock();

    if (!connected)
    {
        return;
    }

    wifi_ap_record_t ap_info = {0};

    if (
        esp_wifi_sta_get_ap_info(
            &ap_info
        ) == ESP_OK
    )
    {
        wifi_lock();

        if (s_status.connected)
        {
            s_status.rssi = ap_info.rssi;
            s_status.channel = ap_info.primary;
        }

        wifi_unlock();
    }
}

/* =====================================================
 * PROCESS AUTOMATIC RECONNECTION
 * ===================================================== */

static void wifi_process_retry(void)
{
    if (!s_driver_started)
    {
        return;
    }

    wifi_lock();

    TickType_t now = xTaskGetTickCount();

    bool retry =
        s_retry_pending &&
        s_status.enabled &&
        !s_status.connected &&
        !s_status.scanning &&
        !s_waiting_disconnect &&
        s_auto_reconnect &&
        s_status.retry_count < WIFI_SERVICE_MAX_RETRIES &&
        (int32_t)(now - s_retry_time) >= 0;

    if (retry)
    {
        s_retry_pending = false;

        s_status.retry_count++;

        s_status.state =
            WIFI_SERVICE_STATE_CONNECTING;

        s_connect_time = now;
    }

    uint32_t retry_count =
        s_status.retry_count;

    wifi_unlock();

    if (!retry)
    {
        return;
    }

    ESP_LOGI(
        TAG,
        "Reconnect attempt %lu/%u",
        (unsigned long)retry_count,
        (unsigned int)WIFI_SERVICE_MAX_RETRIES
    );

    esp_err_t err = esp_wifi_connect();

    if (err != ESP_OK)
    {
        wifi_lock();

        s_status.state =
            WIFI_SERVICE_STATE_DISCONNECTED;

        wifi_schedule_retry();

        wifi_unlock();
    }
}

/* =====================================================
 * PROCESS CONNECTION AND SCAN TIMEOUTS
 * ===================================================== */

static void wifi_process_timeouts(void)
{
    if (!s_driver_started)
    {
        return;
    }

    TickType_t now = xTaskGetTickCount();

    wifi_lock();

    bool connect_timeout =
        s_status.enabled &&
        !s_status.connected &&
        s_status.state ==
            WIFI_SERVICE_STATE_CONNECTING &&
        (now - s_connect_time) >=
            pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS);

    bool scan_timeout =
        s_status.scanning &&
        (now - s_scan_time) >=
            pdMS_TO_TICKS(WIFI_SCAN_TIMEOUT_MS);

    wifi_unlock();

    if (connect_timeout)
    {
        ESP_LOGW(
            TAG,
            "Connection timed out"
        );

        esp_wifi_disconnect();

        wifi_lock();

        wifi_clear_connection_info();

        s_status.state =
            WIFI_SERVICE_STATE_DISCONNECTED;

        wifi_schedule_retry();

        wifi_unlock();
    }

    if (scan_timeout)
    {
        ESP_LOGW(
            TAG,
            "Scan timed out"
        );

        wifi_scan_failed();

        esp_wifi_scan_stop();
    }
}

/* =====================================================
 * PROCESS PENDING BACKGROUND OPERATIONS
 * ===================================================== */

static void wifi_process_pending(void)
{
    wifi_credentials_t credentials = {0};

    wifi_lock();

    bool save =
        s_save_pending &&
        s_status.connected;

    bool check_internet =
        s_internet_pending &&
        s_status.connected;

    if (save)
    {
        credentials = s_current_credentials;

        s_save_pending = false;
    }

    if (check_internet)
    {
        s_internet_pending = false;
    }

    wifi_unlock();

    if (save)
    {
        esp_err_t err =
            wifi_save_credentials(
                &credentials
            );

        if (err != ESP_OK)
        {
            ESP_LOGE(
                TAG,
                "Credential save failed: %s",
                esp_err_to_name(err)
            );
        }
        else
        {
            wifi_lock();

            s_save_on_connect = false;

            wifi_unlock();
        }

        wifi_clear_buffer(
            &credentials,
            sizeof(credentials)
        );
    }

    if (check_internet)
    {
        wifi_check_internet_internal();
    }
}

/* =====================================================
 * PROCESS COMMAND
 * ===================================================== */

static void wifi_process_command(
    const wifi_command_t *command
)
{
    esp_err_t err = ESP_OK;

    switch (command->type)
    {
        case WIFI_CMD_ENABLE:
        {
            err = wifi_enable_driver();

            if (err == ESP_OK)
            {
                wifi_lock();

                bool reconnect =
                    s_status.credentials_saved &&
                    !s_status.connected &&
                    !s_status.scanning &&
                    !s_retry_pending &&
                    s_status.state !=
                        WIFI_SERVICE_STATE_CONNECTING;

                wifi_unlock();

                if (reconnect)
                {
                    err = wifi_reconnect_internal();
                }
            }

            break;
        }

        case WIFI_CMD_DISABLE:

            err = wifi_disable_driver();

            break;

        case WIFI_CMD_SCAN:

            err = wifi_scan_internal();

            break;

        case WIFI_CMD_CONNECT:

            err = wifi_connect_internal(
                command->ssid,
                command->password,
                command->save_credentials
            );

            break;

        case WIFI_CMD_DISCONNECT:

            err = wifi_disconnect_internal();

            break;

        case WIFI_CMD_RECONNECT:

            err = wifi_reconnect_internal();

            break;

        case WIFI_CMD_FORGET:

            err = wifi_disconnect_internal();

            if (err == ESP_OK)
            {
                err = wifi_erase_credentials();
            }

            wifi_lock();

            wifi_clear_buffer(
                &s_current_credentials,
                sizeof(s_current_credentials)
            );

            s_save_on_connect = false;

            wifi_unlock();

            break;

        case WIFI_CMD_CHECK_INTERNET:

            wifi_check_internet_internal();

            break;

        default:

            err = ESP_ERR_INVALID_ARG;

            break;
    }

    if (err != ESP_OK)
    {
        if (
            command->type == WIFI_CMD_SCAN ||
            command->type == WIFI_CMD_CONNECT ||
            command->type == WIFI_CMD_RECONNECT
        )
        {
            wifi_lock();

            if (
                s_status.enabled &&
                !s_status.connected &&
                !s_status.scanning &&
                !s_retry_pending &&
                s_status.state !=
                    WIFI_SERVICE_STATE_CONNECTING
            )
            {
                s_status.state =
                    WIFI_SERVICE_STATE_ERROR;
            }

            wifi_unlock();

            ESP_LOGW(
                TAG,
                "Command failed: %s",
                esp_err_to_name(err)
            );
        }
        else
        {
            wifi_set_error(err);
        }
    }
}

/* =====================================================
 * WIFI SERVICE TASK
 * ===================================================== */

static void wifi_service_task(void *arg)
{
    (void)arg;

    wifi_command_t command = {0};

    TickType_t last_signal_update = 0;

    ESP_LOGI(
        TAG,
        "Wi-Fi service running on Core %d",
        xPortGetCoreID()
    );

    while (true)
    {
        if (
            xQueueReceive(
                s_command_queue,
                &command,
                pdMS_TO_TICKS(
                    WIFI_TASK_INTERVAL_MS
                )
            ) == pdTRUE
        )
        {
            wifi_process_command(&command);
            atomic_fetch_sub(&s_pending_commands, 1);

            wifi_clear_buffer(
                &command,
                sizeof(command)
            );
        }

        /*
         * No driver operations are performed
         * while Wi-Fi is OFF.
         */

        if (s_driver_started)
        {
            wifi_process_timeouts();

            wifi_process_retry();

            wifi_process_pending();

            TickType_t now = xTaskGetTickCount();

            if (
                (now - last_signal_update) >=
                pdMS_TO_TICKS(1000)
            )
            {
                wifi_update_signal_strength();

                last_signal_update = now;
            }
        }
    }
}

/* =====================================================
 * SEND COMMAND TO WIFI SERVICE TASK
 * ===================================================== */

static esp_err_t wifi_send_command(
    const wifi_command_t *command
)
{
    if (command == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    if (
        s_command_queue == NULL ||
        s_mutex == NULL
    )
    {
        return ESP_ERR_INVALID_STATE;
    }

    wifi_lock();

    bool initialized = s_status.initialized;

    wifi_unlock();

    if (!initialized)
    {
        return ESP_ERR_INVALID_STATE;
    }

    atomic_fetch_add(&s_pending_commands, 1);
    if (
        xQueueSend(
            s_command_queue,
            command,
            0
        ) != pdTRUE
    )
    {
        atomic_fetch_sub(&s_pending_commands, 1);
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

/* =====================================================
 * INITIALIZATION FAILURE CLEANUP
 * ===================================================== */

static void wifi_cleanup_service_init(void)
{
    if (s_command_queue != NULL)
    {
        vQueueDelete(s_command_queue);

        s_command_queue = NULL;
    }

    if (s_mutex != NULL)
    {
        vSemaphoreDelete(s_mutex);

        s_mutex = NULL;
    }

    wifi_clear_buffer(
        &s_saved_credentials,
        sizeof(s_saved_credentials)
    );

    wifi_clear_buffer(
        &s_current_credentials,
        sizeof(s_current_credentials)
    );

    memset(
        &s_status,
        0,
        sizeof(s_status)
    );

    s_status.state =
        WIFI_SERVICE_STATE_OFF;
}

/* =====================================================
 * PUBLIC API: INITIALIZE WIFI SERVICE
 *
 * IMPORTANT:
 *
 * This function creates only the service resources.
 *
 * It does NOT initialize:
 *
 * 1. Wi-Fi driver
 * 2. Wi-Fi station interface
 * 3. Wi-Fi radio
 * 4. Wi-Fi event handlers
 *
 * Those resources are initialized when Wi-Fi is ON.
 * ===================================================== */

esp_err_t wifi_service_init(void)
{
    if (s_mutex != NULL)
    {
        wifi_lock();

        bool initialized =
            s_status.initialized;

        wifi_unlock();

        return initialized
            ? ESP_OK
            : ESP_ERR_INVALID_STATE;
    }

    wifi_log_memory("Before Wi-Fi service init");

    s_mutex = xSemaphoreCreateMutex();

    if (s_mutex == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    s_command_queue = xQueueCreate(
        WIFI_QUEUE_LENGTH,
        sizeof(wifi_command_t)
    );

    if (s_command_queue == NULL)
    {
        wifi_cleanup_service_init();

        return ESP_ERR_NO_MEM;
    }

    memset(
        &s_status,
        0,
        sizeof(s_status)
    );

    s_status.state =
        WIFI_SERVICE_STATE_OFF;

    s_status.internet_state =
        WIFI_SERVICE_INTERNET_UNKNOWN;

    esp_err_t err = nvs_flash_init();

    if (err != ESP_OK)
    {
        /*
         * Never erase shared NVS automatically.
         */

        wifi_cleanup_service_init();

        return err;
    }

    err = wifi_load_credentials();

    if (
        err != ESP_OK &&
        err != ESP_ERR_NVS_NOT_FOUND
    )
    {
        ESP_LOGW(
            TAG,
            "Credential load: %s",
            esp_err_to_name(err)
        );
    }

    BaseType_t task_created =
        xTaskCreatePinnedToCore(
            wifi_service_task,
            "wifi_service",
            WIFI_SERVICE_TASK_STACK_SIZE,
            NULL,
            WIFI_TASK_PRIORITY,
            &s_wifi_task,
            WIFI_TASK_CORE
        );

    if (task_created != pdPASS)
    {
        wifi_cleanup_service_init();

        return ESP_ERR_NO_MEM;
    }

    wifi_lock();

    s_status.initialized = true;
    s_status.enabled = false;

    wifi_unlock();

    ESP_LOGI(
        TAG,
        "Wi-Fi service initialized, default OFF"
    );

    ESP_LOGI(
        TAG,
        "Wi-Fi driver initialization deferred"
    );

    wifi_log_memory("After Wi-Fi service init");

    return ESP_OK;
}

/* =====================================================
 * PUBLIC API: ENABLE / DISABLE WIFI
 * ===================================================== */

esp_err_t wifi_service_set_enabled(bool enabled)
{
    wifi_command_t command = {0};

    command.type =
        enabled
        ? WIFI_CMD_ENABLE
        : WIFI_CMD_DISABLE;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: START SCAN
 * ===================================================== */

esp_err_t wifi_service_start_scan(void)
{
    wifi_command_t command = {0};

    command.type = WIFI_CMD_SCAN;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: GET SCAN RESULTS
 * ===================================================== */

esp_err_t wifi_service_get_scan_results(
    wifi_service_network_t *networks,
    size_t max_networks,
    size_t *network_count
)
{
    if (
        networks == NULL ||
        network_count == NULL ||
        max_networks == 0
    )
    {
        return ESP_ERR_INVALID_ARG;
    }

    *network_count = 0;

    if (s_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    wifi_lock();

    if (
        !s_status.initialized ||
        !s_status.enabled ||
        s_status.scanning ||
        !s_status.scan_complete
    )
    {
        wifi_unlock();

        return ESP_ERR_INVALID_STATE;
    }

    size_t count = s_status.network_count;

    if (count > max_networks)
    {
        count = max_networks;
    }

    memcpy(
        networks,
        s_networks,
        count * sizeof(networks[0])
    );

    *network_count = count;

    wifi_unlock();

    return ESP_OK;
}

/* =====================================================
 * PUBLIC API: CONNECT TO NETWORK
 * ===================================================== */

esp_err_t wifi_service_connect(
    const char *ssid,
    const char *password,
    bool save_credentials
)
{
    if (!wifi_credentials_valid(ssid, password))
    {
        return ESP_ERR_INVALID_ARG;
    }

    wifi_command_t command = {0};

    command.type = WIFI_CMD_CONNECT;

    command.save_credentials =
        save_credentials;

    snprintf(
        command.ssid,
        sizeof(command.ssid),
        "%s",
        ssid
    );

    snprintf(
        command.password,
        sizeof(command.password),
        "%s",
        password
    );

    esp_err_t err = wifi_send_command(
        &command
    );

    wifi_clear_buffer(
        &command,
        sizeof(command)
    );

    return err;
}

/* =====================================================
 * PUBLIC API: DISCONNECT
 * ===================================================== */

esp_err_t wifi_service_disconnect(void)
{
    wifi_command_t command = {0};

    command.type = WIFI_CMD_DISCONNECT;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: RECONNECT
 * ===================================================== */

esp_err_t wifi_service_reconnect(void)
{
    wifi_command_t command = {0};

    command.type = WIFI_CMD_RECONNECT;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: FORGET NETWORK
 * ===================================================== */

esp_err_t wifi_service_forget_network(void)
{
    wifi_command_t command = {0};

    command.type = WIFI_CMD_FORGET;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: CHECK INTERNET
 * ===================================================== */

esp_err_t wifi_service_check_internet(void)
{
    wifi_command_t command = {0};

    command.type = WIFI_CMD_CHECK_INTERNET;

    return wifi_send_command(&command);
}

/* =====================================================
 * PUBLIC API: GET WIFI STATUS
 * ===================================================== */

esp_err_t wifi_service_get_status(
    wifi_service_status_t *status
)
{
    if (status == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    memset(
        status,
        0,
        sizeof(*status)
    );

    if (s_mutex == NULL)
    {
        return ESP_ERR_INVALID_STATE;
    }

    wifi_lock();

    *status = s_status;

    wifi_unlock();

    return status->initialized
        ? ESP_OK
        : ESP_ERR_INVALID_STATE;
}