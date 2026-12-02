#include "ota_service.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <ctype.h>
#include <math.h>
#include "lwip/netdb.h"
#include "lwip/inet.h"
#include "esp_wifi.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_app_desc.h"
#include "esp_heap_caps.h"

#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_crt_bundle.h"

#include "mbedtls/sha256.h"

#include "cJSON.h"

/* =====================================================
 * CONFIGURATION
 * ===================================================== */

#define TAG "OTA_SERVICE"

#define OTA_TASK_STACK_SIZE       8192
#define OTA_TASK_PRIORITY         3
#define OTA_TASK_CORE             0

#define OTA_HTTP_TIMEOUT_MS       30000
#define OTA_CONNECT_ATTEMPTS       3
#define OTA_RETRY_DELAY_MS         1500

#define OTA_HTTP_RX_BUFFER        2048
#define OTA_HTTP_TX_BUFFER        1024

#define OTA_HASH_BUFFER_SIZE      4096

#define OTA_RESTART_DELAY_MS      2000

#define OTA_ALLOWED_URL_PREFIX \
    "https://raw.githubusercontent.com/" \
    "sridharkbd3-star/NEXUS-Firmware-OTA/" \
    "refs/heads/main/firmware/"

/* =====================================================
 * GLOBAL STATE
 * ===================================================== */

static portMUX_TYPE s_lock =
    portMUX_INITIALIZER_UNLOCKED;

static bool s_initialized = false;

static ota_service_status_t s_status = {
    .state = OTA_SERVICE_IDLE,
    .running = false,
    .progress = 0,
    .last_error = ESP_OK
};

static ota_firmware_info_t s_firmware = {0};

/* =====================================================
 * MEMORY DIAGNOSTICS
 * ===================================================== */

static void ota_log_memory(const char *stage)
{
    ESP_LOGI(
        TAG,
        "%s | Internal: %u | Largest: %u | PSRAM: %u",
        stage,

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        ),

        (unsigned int)heap_caps_get_largest_free_block(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        ),

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM |
            MALLOC_CAP_8BIT
        )
    );
}

/* =====================================================
 * SAFE STRING COPY
 * ===================================================== */

static bool ota_copy_string(
    char *destination,
    size_t destination_size,
    const char *source)
{
    if (
        destination == NULL ||
        source == NULL ||
        destination_size == 0
    ) {
        return false;
    }

    size_t length = strlen(source);

    if (length >= destination_size) {
        return false;
    }

    memcpy(
        destination,
        source,
        length + 1
    );

    return true;
}

/* =====================================================
 * UPDATE SERVICE STATE
 * ===================================================== */

static void ota_set_state(
    ota_service_state_t state,
    bool running,
    esp_err_t error,
    const char *message)
{
    portENTER_CRITICAL(&s_lock);

    s_status.state = state;

    s_status.running = running;

    s_status.last_error = error;

    if (message != NULL) {

        snprintf(
            s_status.message,
            sizeof(s_status.message),
            "%s",
            message
        );
    }

    portEXIT_CRITICAL(&s_lock);
}

/* =====================================================
 * UPDATE DOWNLOAD PROGRESS
 * ===================================================== */

static void ota_set_progress(
    int32_t downloaded,
    int32_t total,
    uint8_t progress)
{
    portENTER_CRITICAL(&s_lock);

    s_status.bytes_downloaded =
        downloaded;

    s_status.total_bytes =
        total;

    s_status.progress =
        progress;

    portEXIT_CRITICAL(&s_lock);
}

/* =====================================================
 * REPORT OTA FAILURE
 * ===================================================== */

static void ota_set_failure(
    esp_err_t error,
    const char *message)
{
    ESP_LOGE(
        TAG,
        "%s: %s",
        message,
        esp_err_to_name(error)
    );

    portENTER_CRITICAL(&s_lock);

    s_status.state =
        OTA_SERVICE_FAILED;

    s_status.running = false;

    s_status.last_error = error;

    /*
     * Require a fresh manifest check before retrying.
     */

    s_status.update_available = false;

    memset(
        &s_firmware,
        0,
        sizeof(s_firmware)
    );

    snprintf(
        s_status.message,
        sizeof(s_status.message),
        "%s",
        message
    );

    portEXIT_CRITICAL(&s_lock);
}

/* =====================================================
 * PARSE NUMERIC FIRMWARE VERSION
 *
 * Supported format:
 *
 * MAJOR.MINOR.PATCH
 *
 * Example:
 *
 * 1.0.0
 * 1.2.5
 * 2.0.0
 * ===================================================== */

static bool ota_parse_version(
    const char *version,
    uint32_t parts[3])
{
    if (
        version == NULL ||
        parts == NULL
    ) {
        return false;
    }

    const char *p = version;

    for (int i = 0; i < 3; i++) {

        if (
            !isdigit(
                (unsigned char)*p
            )
        ) {
            return false;
        }

        uint32_t value = 0;

        while (
            isdigit(
                (unsigned char)*p
            )
        ) {

            uint32_t digit =
                (uint32_t)(*p - '0');

            if (
                value >
                (UINT32_MAX - digit) / 10U
            ) {
                return false;
            }

            value =
                value * 10U + digit;

            p++;
        }

        parts[i] = value;

        if (i < 2) {

            if (*p != '.') {
                return false;
            }

            p++;

        } else {

            if (*p != '\0') {
                return false;
            }
        }
    }

    return true;
}

/* =====================================================
 * COMPARE FIRMWARE VERSIONS
 *
 * result =  1 : Server version is newer
 * result =  0 : Same version
 * result = -1 : Server version is older
 * ===================================================== */

static bool ota_compare_versions(
    const char *server_version,
    const char *current_version,
    int *result)
{
    uint32_t server[3] = {0};

    uint32_t current[3] = {0};

    if (result == NULL) {
        return false;
    }

    if (
        !ota_parse_version(
            server_version,
            server
        )
    ) {
        return false;
    }

    if (
        !ota_parse_version(
            current_version,
            current
        )
    ) {
        return false;
    }

    *result = 0;

    for (int i = 0; i < 3; i++) {

        if (server[i] > current[i]) {

            *result = 1;

            return true;
        }

        if (server[i] < current[i]) {

            *result = -1;

            return true;
        }
    }

    return true;
}

/* =====================================================
 * VALIDATE SHA-256 STRING
 * ===================================================== */

static bool ota_valid_sha256(
    const char *hash)
{
    if (hash == NULL) {
        return false;
    }

    if (strlen(hash) != 64) {
        return false;
    }

    for (size_t i = 0; i < 64; i++) {

        if (
            !isxdigit(
                (unsigned char)hash[i]
            )
        ) {
            return false;
        }
    }

    return true;
}

/* =====================================================
 * VALIDATE FIRMWARE DOWNLOAD URL
 *
 * Accept firmware only from our dedicated
 * GitHub repository.
 * ===================================================== */

static bool ota_valid_firmware_url(
    const char *url)
{
    if (url == NULL) {
        return false;
    }

    size_t length = strlen(url);

    if (
        length == 0 ||
        length >= OTA_SERVICE_URL_MAX_SIZE
    ) {
        return false;
    }

    const size_t prefix_length =
        strlen(OTA_ALLOWED_URL_PREFIX);

    if (
        strncmp(
            url,
            OTA_ALLOWED_URL_PREFIX,
            prefix_length
        ) != 0
    ) {
        return false;
    }

    const char *filename =
        url + prefix_length;

    size_t filename_length =
        strlen(filename);

    if (filename_length <= 4) {
        return false;
    }

    /*
     * Prevent paths, query strings and encoded
     * characters from changing the intended URL.
     */

    for (
        size_t i = 0;
        i < filename_length;
        i++
    ) {

        unsigned char ch =
            (unsigned char)filename[i];

        if (
            !isalnum(ch) &&
            ch != '_' &&
            ch != '-' &&
            ch != '.'
        ) {
            return false;
        }
    }

    if (
        strcmp(
            filename +
                filename_length - 4,
            ".bin"
        ) != 0
    ) {
        return false;
    }

    return true;
}

/* =====================================================
 * INITIALIZE OTA SERVICE
 * ===================================================== */

esp_err_t ota_service_init(void)
{
    const esp_app_desc_t *app_info =
        esp_app_get_description();

    if (app_info == NULL) {

        return ESP_FAIL;
    }

    uint32_t version_parts[3];

    if (
        !ota_parse_version(
            app_info->version,
            version_parts
        )
    ) {

        ESP_LOGE(
            TAG,
            "Invalid installed version: %s",
            app_info->version
        );

        ESP_LOGE(
            TAG,
            "Expected version format: "
            "MAJOR.MINOR.PATCH"
        );

        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_lock);

    if (s_initialized) {

        portEXIT_CRITICAL(&s_lock);

        return ESP_OK;
    }

    memset(
        &s_status,
        0,
        sizeof(s_status)
    );

    memset(
        &s_firmware,
        0,
        sizeof(s_firmware)
    );

    s_status.state =
        OTA_SERVICE_IDLE;

    s_status.last_error =
        ESP_OK;

    snprintf(
        s_status.current_version,
        sizeof(s_status.current_version),
        "%s",
        app_info->version
    );

    snprintf(
        s_status.message,
        sizeof(s_status.message),
        "Check for firmware updates"
    );

    s_initialized = true;

    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "NEXUS OTA SERVICE INITIALIZED"
    );

    ESP_LOGI(
        TAG,
        "Project: %s",
        app_info->project_name
    );

    ESP_LOGI(
        TAG,
        "Current firmware: %s",
        app_info->version
    );

    ESP_LOGI(
        TAG,
        "Manifest: %s",
        OTA_MANIFEST_URL
    );

    const esp_partition_t *running =
        esp_ota_get_running_partition();

    if (running != NULL) {

        ESP_LOGI(
            TAG,
            "Running partition: %s",
            running->label
        );

        ESP_LOGI(
            TAG,
            "Partition address: 0x%08lx",
            (unsigned long)running->address
        );
    }

    ESP_LOGI(
        TAG,
        "================================"
    );

    return ESP_OK;
}

/* =====================================================
 * GET CURRENT FIRMWARE VERSION
 * ===================================================== */

esp_err_t ota_service_get_current_version(
    char *version,
    size_t version_size)
{
    if (
        version == NULL ||
        version_size == 0
    ) {
        return ESP_ERR_INVALID_ARG;
    }

    const esp_app_desc_t *app_info =
        esp_app_get_description();

    if (app_info == NULL) {

        return ESP_FAIL;
    }

    if (
        !ota_copy_string(
            version,
            version_size,
            app_info->version
        )
    ) {
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}

/* =====================================================
 * GET SERVICE STATUS
 * ===================================================== */

esp_err_t ota_service_get_status(
    ota_service_status_t *status)
{
    if (status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_lock);

    *status = s_status;

    portEXIT_CRITICAL(&s_lock);

    return ESP_OK;
}

/* =====================================================
 * CHECK WHETHER OTA SERVICE IS BUSY
 * ===================================================== */

bool ota_service_is_running(void)
{
    bool running;

    portENTER_CRITICAL(&s_lock);

    running = s_status.running;

    portEXIT_CRITICAL(&s_lock);

    return running;
}

/* =====================================================
 * CHECK WHETHER A NEW UPDATE IS AVAILABLE
 * ===================================================== */

bool ota_service_is_update_available(void)
{
    bool available;

    portENTER_CRITICAL(&s_lock);

    available =
        s_firmware.valid &&
        s_firmware.update_available &&
        s_status.update_available &&
        !s_status.running;

    portEXIT_CRITICAL(&s_lock);

    return available;
}

/* =====================================================
 * GET VALIDATED FIRMWARE INFORMATION
 * ===================================================== */

esp_err_t ota_service_get_firmware_info(
    ota_firmware_info_t *info)
{
    if (info == NULL) {

        return ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_lock);

    *info = s_firmware;

    portEXIT_CRITICAL(&s_lock);

    return info->valid
        ? ESP_OK
        : ESP_ERR_NOT_FOUND;
}

/* =====================================================
 * DOWNLOAD GITHUB MANIFEST
 *
 * Only version.json is downloaded here.
 *
 * No firmware partition is modified.
 * ===================================================== */

static esp_err_t ota_download_manifest_once(
    char **output)
{
    if (output == NULL) {

        return ESP_ERR_INVALID_ARG;
    }

    *output = NULL;

    char *buffer = heap_caps_calloc(
        1,
        OTA_MANIFEST_MAX_SIZE + 1,
        MALLOC_CAP_SPIRAM |
        MALLOC_CAP_8BIT
    );

    if (buffer == NULL) {

        return ESP_ERR_NO_MEM;
    }

    esp_http_client_config_t config = {

        .url = OTA_MANIFEST_URL,

        .method = HTTP_METHOD_GET,

        .timeout_ms = OTA_HTTP_TIMEOUT_MS,

        .buffer_size = OTA_HTTP_RX_BUFFER,

        .buffer_size_tx = OTA_HTTP_TX_BUFFER,

        .crt_bundle_attach =
            esp_crt_bundle_attach,

        .skip_cert_common_name_check =
            false,

        .disable_auto_redirect =
            true,

        .keep_alive_enable =
            false
    };

    esp_http_client_handle_t client =
        esp_http_client_init(
            &config
        );

    if (client == NULL) {

        heap_caps_free(buffer);

        return ESP_FAIL;
    }

    esp_err_t err = ESP_OK;

    bool opened = false;

    size_t received = 0;

    esp_http_client_set_header(
        client,
        "Accept",
        "application/json"
    );

    esp_http_client_set_header(
        client,
        "Accept-Encoding",
        "identity"
    );

    esp_http_client_set_header(
        client,
        "Cache-Control",
        "no-cache"
    );

    ESP_LOGI(
        TAG,
        "Connecting to GitHub manifest"
    );

    err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        int socket_errno = esp_http_client_get_errno(client);
        int tls_code = 0, tls_flags = 0;
        esp_err_t tls_error = esp_http_client_get_and_clear_last_tls_error(
            client, &tls_code, &tls_flags);
        ESP_LOGE(TAG, "HTTP open: %s; errno=%d; TLS=%s; mbedTLS=%d; flags=0x%x",
                 esp_err_to_name(err), socket_errno,
                 esp_err_to_name(tls_error), tls_code, (unsigned)tls_flags);
        goto cleanup;
    }

    opened = true;

    int64_t content_length =
        esp_http_client_fetch_headers(
            client
        );

    int status_code =
        esp_http_client_get_status_code(
            client
        );

    ESP_LOGI(
        TAG,
        "Manifest HTTP status: %d",
        status_code
    );

    if (status_code != 200) {

        err = ESP_FAIL;

        goto cleanup;
    }

    if (
        content_length >
        OTA_MANIFEST_MAX_SIZE
    ) {

        err = ESP_ERR_INVALID_SIZE;

        goto cleanup;
    }

    while (
        received <
        OTA_MANIFEST_MAX_SIZE + 1
    ) {

        int read_length =
            esp_http_client_read(
                client,
                buffer + received,
                OTA_MANIFEST_MAX_SIZE +
                    1 - received
            );

        if (read_length < 0) {

            err = ESP_FAIL;

            goto cleanup;
        }

        if (read_length == 0) {

            break;
        }

        received += read_length;

        if (
            received >
            OTA_MANIFEST_MAX_SIZE
        ) {

            err = ESP_ERR_INVALID_SIZE;

            goto cleanup;
        }
    }

    if (
        received == 0 ||
        !esp_http_client_is_complete_data_received(
            client
        )
    ) {

        err = ESP_FAIL;

        goto cleanup;
    }

    if (
        content_length > 0 &&
        received != (size_t)content_length
    ) {

        err = ESP_ERR_INVALID_SIZE;

        goto cleanup;
    }

    if (
        memchr(
            buffer,
            '\0',
            received
        ) != NULL
    ) {

        err = ESP_ERR_INVALID_RESPONSE;

        goto cleanup;
    }

    buffer[received] = '\0';

    ESP_LOGI(
        TAG,
        "Manifest downloaded: %u bytes",
        (unsigned int)received
    );

    ESP_LOGI(
        TAG,
        "Manifest:\n%s",
        buffer
    );

cleanup:

    if (opened) {

        esp_http_client_close(
            client
        );
    }

    esp_http_client_cleanup(
        client
    );

    if (err != ESP_OK) {

        heap_caps_free(buffer);

        return err;
    }

    *output = buffer;

    return ESP_OK;
}

/* DNS diagnostics: keep the original HTTPS hostname for SNI and validation. */
static void ota_log_dns(void)
{
    struct addrinfo hints = {0};
    struct addrinfo *result = NULL;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    int rc = getaddrinfo("raw.githubusercontent.com", "443", &hints, &result);
    if (rc != 0) {
        ESP_LOGW(TAG, "GitHub IPv4 DNS lookup failed: %d", rc);
        return;
    }
    for (struct addrinfo *it = result; it != NULL; it = it->ai_next) {
        if (it->ai_family == AF_INET && it->ai_addr != NULL) {
            char ip[INET_ADDRSTRLEN];
            const struct sockaddr_in *addr = (const struct sockaddr_in *)it->ai_addr;
            if (inet_ntop(AF_INET, &addr->sin_addr, ip, sizeof(ip))) {
                ESP_LOGI(TAG, "GitHub DNS IPv4: %s", ip);
            }
        }
    }
    if (result != NULL) freeaddrinfo(result);
}

static bool ota_disable_wifi_ps(wifi_ps_type_t *previous)
{
    if (esp_wifi_get_ps(previous) != ESP_OK) return false;
    esp_err_t err = esp_wifi_set_ps(WIFI_PS_NONE);
    ESP_LOGI(TAG, "Disable Wi-Fi power save: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

static void ota_restore_wifi_ps(bool changed, wifi_ps_type_t previous)
{
    if (changed) {
        esp_err_t err = esp_wifi_set_ps(previous);
        ESP_LOGI(TAG, "Restore Wi-Fi power save: %s", esp_err_to_name(err));
    }
}

static esp_err_t ota_download_manifest(char **output)
{
    if (output == NULL) return ESP_ERR_INVALID_ARG;
    *output = NULL;
    wifi_ps_type_t previous = WIFI_PS_NONE;
    bool changed = ota_disable_wifi_ps(&previous);
    esp_err_t err = ESP_FAIL;
    for (int attempt = 1; attempt <= OTA_CONNECT_ATTEMPTS; ++attempt) {
        ESP_LOGI(TAG, "Manifest attempt %d/%d", attempt, OTA_CONNECT_ATTEMPTS);
        ota_log_dns();
        err = ota_download_manifest_once(output);
        if (err != ESP_ERR_HTTP_CONNECT) break;
        if (attempt < OTA_CONNECT_ATTEMPTS) {
            vTaskDelay(pdMS_TO_TICKS(OTA_RETRY_DELAY_MS));
        }
    }
    ota_restore_wifi_ps(changed, previous);
    return err;
}

/* =====================================================
 * PARSE AND VALIDATE GITHUB MANIFEST
 * ===================================================== */

static esp_err_t ota_parse_manifest(
    const char *manifest,
    ota_firmware_info_t *firmware)
{
    if (
        manifest == NULL ||
        firmware == NULL
    ) {

        return ESP_ERR_INVALID_ARG;
    }

    memset(
        firmware,
        0,
        sizeof(*firmware)
    );

    cJSON *root =
        cJSON_ParseWithOpts(
            manifest,
            NULL,
            true
        );

    if (root == NULL) {

        ESP_LOGE(
            TAG,
            "Invalid JSON manifest"
        );

        return ESP_ERR_INVALID_RESPONSE;
    }

    esp_err_t err =
        ESP_ERR_INVALID_RESPONSE;

    if (!cJSON_IsObject(root)) {

        goto cleanup;
    }

    cJSON *device =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "device"
        );

    cJSON *chip =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "chip"
        );

    cJSON *available =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "update_available"
        );

    cJSON *version =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "version"
        );

    cJSON *url =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "firmware_url"
        );

    cJSON *size =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "size"
        );

    cJSON *sha256 =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "sha256"
        );

    cJSON *notes =
        cJSON_GetObjectItemCaseSensitive(
            root,
            "release_notes"
        );

    /* Validate device identity. */

    if (
        !cJSON_IsString(device) ||
        strcmp(
            device->valuestring,
            OTA_DEVICE_NAME
        ) != 0
    ) {

        ESP_LOGE(
            TAG,
            "Incorrect device identity"
        );

        goto cleanup;
    }

    /* Validate target chip. */

    if (
        !cJSON_IsString(chip) ||
        strcmp(
            chip->valuestring,
            OTA_CHIP_NAME
        ) != 0
    ) {

        ESP_LOGE(
            TAG,
            "Incorrect target chip"
        );

        goto cleanup;
    }

    /* Validate update availability flag. */

    if (!cJSON_IsBool(available)) {

        goto cleanup;
    }

    /* Validate firmware version. */

    if (!cJSON_IsString(version)) {

        goto cleanup;
    }

    uint32_t version_parts[3];

    if (
        !ota_parse_version(
            version->valuestring,
            version_parts
        )
    ) {

        ESP_LOGE(
            TAG,
            "Invalid server firmware version"
        );

        goto cleanup;
    }

    if (
        !ota_copy_string(
            firmware->version,
            sizeof(firmware->version),
            version->valuestring
        )
    ) {

        goto cleanup;
    }

    /* Store release notes if supplied. */

    if (cJSON_IsString(notes)) {

        snprintf(
            firmware->release_notes,
            sizeof(firmware->release_notes),
            "%s",
            notes->valuestring
        );
    }

    firmware->update_available =
        cJSON_IsTrue(available);

    /*
     * Initial repository state:
     *
     * update_available = false
     * firmware_url = ""
     * size = 0
     * sha256 = ""
     *
     * This is a valid manifest.
     */

    if (!firmware->update_available) {

        firmware->valid = true;

        err = ESP_OK;

        goto cleanup;
    }

    /* Validate firmware URL. */

    if (
        !cJSON_IsString(url) ||
        !ota_valid_firmware_url(
            url->valuestring
        )
    ) {

        ESP_LOGE(
            TAG,
            "Invalid firmware URL"
        );

        goto cleanup;
    }

    if (
        !ota_copy_string(
            firmware->firmware_url,
            sizeof(firmware->firmware_url),
            url->valuestring
        )
    ) {

        goto cleanup;
    }

    /* Validate firmware size. */

    if (!cJSON_IsNumber(size)) {

        goto cleanup;
    }

    double image_size =
        size->valuedouble;

    if (
        !isfinite(image_size) ||
        image_size <= 0 ||
        image_size >
            OTA_MAX_FIRMWARE_SIZE
    ) {

        ESP_LOGE(
            TAG,
            "Invalid firmware size"
        );

        goto cleanup;
    }

    uint32_t converted_size =
        (uint32_t)image_size;

    if (
        image_size !=
        (double)converted_size
    ) {

        goto cleanup;
    }

    firmware->size =
        converted_size;

    /* Validate SHA-256 hash. */

    if (
        !cJSON_IsString(sha256) ||
        !ota_valid_sha256(
            sha256->valuestring
        )
    ) {

        ESP_LOGE(
            TAG,
            "Invalid SHA-256 value"
        );

        goto cleanup;
    }

    for (size_t i = 0; i < 64; i++) {

        firmware->sha256[i] =
            (char)tolower(
                (unsigned char)
                    sha256->valuestring[i]
            );
    }

    firmware->sha256[64] = '\0';

    firmware->valid = true;

    err = ESP_OK;

cleanup:

    cJSON_Delete(root);

    if (err != ESP_OK) {

        memset(
            firmware,
            0,
            sizeof(*firmware)
        );
    }

    return err;
}

/* =====================================================
 * CHECK FOR UPDATE WORKER TASK
 * ===================================================== */

static void ota_check_task(void *arg)
{
    (void)arg;

    char *manifest = NULL;

    ota_firmware_info_t firmware = {0};

    char current_version[
        OTA_VERSION_MAX_SIZE
    ] = {0};

    esp_err_t err;

    ota_log_memory(
        "Before GitHub update check"
    );

    ESP_LOGI(
        TAG,
        "Checking for firmware updates"
    );

    err =
        ota_service_get_current_version(
            current_version,
            sizeof(current_version)
        );

    if (err != ESP_OK) {

        ota_set_failure(
            err,
            "Cannot read installed version"
        );

        goto task_exit;
    }

    err =
        ota_download_manifest(
            &manifest
        );

    if (err != ESP_OK) {

        ota_set_failure(
            err,
            "GitHub connection failed"
        );

        goto task_exit;
    }

    err =
        ota_parse_manifest(
            manifest,
            &firmware
        );

    heap_caps_free(manifest);

    manifest = NULL;

    if (err != ESP_OK) {

        ota_set_failure(
            err,
            "Invalid firmware manifest"
        );

        goto task_exit;
    }

    int comparison = 0;

    if (
        !ota_compare_versions(
            firmware.version,
            current_version,
            &comparison
        )
    ) {

        ota_set_failure(
            ESP_ERR_INVALID_ARG,
            "Invalid firmware version"
        );

        goto task_exit;
    }

    ESP_LOGI(
        TAG,
        "Installed firmware: %s",
        current_version
    );

    ESP_LOGI(
        TAG,
        "GitHub firmware: %s",
        firmware.version
    );

    bool new_update =
        firmware.update_available &&
        comparison > 0;

    firmware.update_available =
        new_update;

    if (new_update) {

        const esp_partition_t *target =
            esp_ota_get_next_update_partition(
                NULL
            );

        if (
            target == NULL ||
            firmware.size > target->size
        ) {

            ota_set_failure(
                ESP_ERR_INVALID_SIZE,
                "Firmware exceeds OTA partition"
            );

            goto task_exit;
        }
    }

    portENTER_CRITICAL(&s_lock);

    s_firmware = firmware;

    s_status.update_available =
        new_update;

    snprintf(
        s_status.latest_version,
        sizeof(s_status.latest_version),
        "%s",
        firmware.version
    );

    snprintf(
        s_status.release_notes,
        sizeof(s_status.release_notes),
        "%s",
        firmware.release_notes
    );

    s_status.last_error = ESP_OK;

    if (new_update) {

        s_status.state =
            OTA_SERVICE_UPDATE_AVAILABLE;

        snprintf(
            s_status.message,
            sizeof(s_status.message),
            "New firmware V%s available",
            firmware.version
        );

    } else {

        s_status.state =
            OTA_SERVICE_UP_TO_DATE;

        snprintf(
            s_status.message,
            sizeof(s_status.message),
            "%s",

            comparison < 0
                ? "Older firmware ignored"
                : "No update available"
        );
    }

    s_status.running = false;

    portEXIT_CRITICAL(&s_lock);

    if (new_update) {

        ESP_LOGI(
            TAG,
            "NEW FIRMWARE AVAILABLE: V%s",
            firmware.version
        );

        ESP_LOGI(
            TAG,
            "Firmware size: %lu bytes",
            (unsigned long)firmware.size
        );

        ESP_LOGI(
            TAG,
            "Waiting for user confirmation"
        );

    } else {

        ESP_LOGI(
            TAG,
            "No newer firmware available"
        );
    }

task_exit:

    if (manifest != NULL) {

        heap_caps_free(manifest);
    }

    ota_log_memory(
        "After GitHub update check"
    );

    vTaskDelete(NULL);
}

/* =====================================================
 * START ASYNCHRONOUS UPDATE CHECK
 * ===================================================== */

esp_err_t ota_service_check_for_update(void)
{
    esp_err_t err =
        ota_service_init();

    if (err != ESP_OK) {

        return err;
    }

    portENTER_CRITICAL(&s_lock);

    if (s_status.running) {

        portEXIT_CRITICAL(&s_lock);

        return ESP_ERR_INVALID_STATE;
    }

    memset(
        &s_firmware,
        0,
        sizeof(s_firmware)
    );

    s_status.state =
        OTA_SERVICE_CHECKING;

    s_status.running = true;

    s_status.update_available = false;

    s_status.progress = 0;

    s_status.bytes_downloaded = 0;

    s_status.total_bytes = 0;

    s_status.last_error = ESP_OK;

    s_status.latest_version[0] = '\0';

    s_status.release_notes[0] = '\0';

    snprintf(
        s_status.message,
        sizeof(s_status.message),
        "Checking GitHub..."
    );

    portEXIT_CRITICAL(&s_lock);

    BaseType_t result =
        xTaskCreatePinnedToCore(
            ota_check_task,
            "ota_check",
            OTA_TASK_STACK_SIZE,
            NULL,
            OTA_TASK_PRIORITY,
            NULL,
            OTA_TASK_CORE
        );

    if (result != pdPASS) {

        ota_set_failure(
            ESP_ERR_NO_MEM,
            "Cannot create update check task"
        );

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

/* =====================================================
 * VERIFY SHA-256 OF DOWNLOADED FIRMWARE
 *
 * Read the exact downloaded bytes from the
 * inactive OTA partition.
 *
 * Do not switch boot partitions until the
 * expected hash has been verified.
 * ===================================================== */

static esp_err_t ota_verify_sha256(
    const esp_partition_t *partition,
    uint32_t image_size,
    const char *expected_hash)
{
    if (
        partition == NULL ||
        image_size == 0 ||
        image_size > partition->size ||
        !ota_valid_sha256(expected_hash)
    ) {

        return ESP_ERR_INVALID_ARG;
    }

    uint8_t *buffer =
        heap_caps_malloc(
            OTA_HASH_BUFFER_SIZE,
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        );

    if (buffer == NULL) {

        return ESP_ERR_NO_MEM;
    }

    unsigned char digest[32] = {0};

    char calculated_hash[65] = {0};

    mbedtls_sha256_context context;

    mbedtls_sha256_init(
        &context
    );

    esp_err_t err = ESP_OK;

    int ret =
        mbedtls_sha256_starts(
            &context,
            0
        );

    if (ret != 0) {

        err = ESP_FAIL;

        goto cleanup;
    }

    uint32_t offset = 0;

    while (offset < image_size) {

        uint32_t remaining =
            image_size - offset;

        size_t chunk =
            remaining >
                OTA_HASH_BUFFER_SIZE

            ? OTA_HASH_BUFFER_SIZE

            : remaining;

        err =
            esp_partition_read(
                partition,
                offset,
                buffer,
                chunk
            );

        if (err != ESP_OK) {

            goto cleanup;
        }

        ret =
            mbedtls_sha256_update(
                &context,
                buffer,
                chunk
            );

        if (ret != 0) {

            err = ESP_FAIL;

            goto cleanup;
        }

        offset += chunk;

        if ((offset % 65536U) == 0) {

            vTaskDelay(1);
        }
    }

    ret =
        mbedtls_sha256_finish(
            &context,
            digest
        );

    if (ret != 0) {

        err = ESP_FAIL;

        goto cleanup;
    }

    static const char hex[] =
        "0123456789abcdef";

    for (size_t i = 0; i < 32; i++) {

        calculated_hash[i * 2] =
            hex[digest[i] >> 4];

        calculated_hash[i * 2 + 1] =
            hex[digest[i] & 0x0F];
    }

    calculated_hash[64] = '\0';

    ESP_LOGI(
        TAG,
        "Expected SHA-256: %s",
        expected_hash
    );

    ESP_LOGI(
        TAG,
        "Computed SHA-256: %s",
        calculated_hash
    );

    if (
        strcmp(
            calculated_hash,
            expected_hash
        ) != 0
    ) {

        ESP_LOGE(
            TAG,
            "Firmware SHA-256 mismatch"
        );

        err = ESP_ERR_INVALID_CRC;

        goto cleanup;
    }

    ESP_LOGI(
        TAG,
        "Firmware SHA-256 verified"
    );

cleanup:

    mbedtls_sha256_free(
        &context
    );

    heap_caps_free(
        buffer
    );

    return err;
}

/* =====================================================
 * VALIDATE DOWNLOADED APPLICATION METADATA
 * ===================================================== */

static esp_err_t ota_validate_image(
    const esp_app_desc_t *incoming,
    const ota_firmware_info_t *firmware)
{
    if (
        incoming == NULL ||
        firmware == NULL
    ) {

        return ESP_ERR_INVALID_ARG;
    }

    const esp_app_desc_t *current =
        esp_app_get_description();

    if (current == NULL) {

        return ESP_FAIL;
    }

    ESP_LOGI(
        TAG,
        "Incoming project: %.32s",
        incoming->project_name
    );

    ESP_LOGI(
        TAG,
        "Incoming firmware version: %.32s",
        incoming->version
    );

    if (
        memchr(
            incoming->project_name,
            '\0',
            sizeof(incoming->project_name)
        ) == NULL ||

        memchr(
            incoming->version,
            '\0',
            sizeof(incoming->version)
        ) == NULL
    ) {

        return ESP_ERR_INVALID_RESPONSE;
    }

    /*
     * Reject firmware belonging to a different
     * ESP-IDF application project.
     */

    if (
        strcmp(
            incoming->project_name,
            current->project_name
        ) != 0
    ) {

        ESP_LOGE(
            TAG,
            "Firmware project name mismatch"
        );

        return ESP_ERR_INVALID_ARG;
    }

    /*
     * Ensure the embedded firmware version
     * matches GitHub version.json.
     */

    if (
        strcmp(
            incoming->version,
            firmware->version
        ) != 0
    ) {

        ESP_LOGE(
            TAG,
            "Firmware version mismatch"
        );

        return ESP_ERR_INVALID_ARG;
    }

    int comparison = 0;

    if (
        !ota_compare_versions(
            incoming->version,
            current->version,
            &comparison
        )
    ) {

        return ESP_ERR_INVALID_ARG;
    }

    if (comparison <= 0) {

        ESP_LOGE(
            TAG,
            "Same or older firmware rejected"
        );

        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(
        TAG,
        "Firmware metadata verified"
    );

    return ESP_OK;
}

/* =====================================================
 * FIRMWARE INSTALLATION WORKER TASK
 * ===================================================== */

static void ota_install_task(void *arg)
{
    (void)arg;

    ota_firmware_info_t firmware = {0};

    esp_https_ota_handle_t handle =
        NULL;

    esp_err_t err = ESP_OK;

    const char *error_message =
        "Firmware installation failed";
    wifi_ps_type_t previous_ps = WIFI_PS_NONE;
    bool ps_changed = false;

    portENTER_CRITICAL(&s_lock);

    firmware = s_firmware;

    portEXIT_CRITICAL(&s_lock);

    if (
        !firmware.valid ||
        !firmware.update_available ||
        !ota_valid_firmware_url(
            firmware.firmware_url
        )
    ) {

        err = ESP_ERR_INVALID_STATE;

        error_message =
            "No validated firmware available";

        goto failed;
    }

    ota_log_memory(
        "Before firmware installation"
    );

    const esp_partition_t *target =
        esp_ota_get_next_update_partition(
            NULL
        );

    const esp_partition_t *running =
        esp_ota_get_running_partition();

    if (
        target == NULL ||
        running == NULL ||
        target->address ==
            running->address
    ) {

        err = ESP_ERR_INVALID_STATE;

        error_message =
            "No inactive OTA partition";

        goto failed;
    }

    if (
        firmware.size == 0 ||
        firmware.size > target->size
    ) {

        err = ESP_ERR_INVALID_SIZE;

        error_message =
            "Firmware too large";

        goto failed;
    }

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "STARTING NEXUS FIRMWARE UPDATE"
    );

    ESP_LOGI(
        TAG,
        "Target version: %s",
        firmware.version
    );

    ESP_LOGI(
        TAG,
        "Running partition: %s",
        running->label
    );

    ESP_LOGI(
        TAG,
        "Target partition: %s",
        target->label
    );

    ESP_LOGI(
        TAG,
        "Firmware URL: %s",
        firmware.firmware_url
    );

    ESP_LOGI(
        TAG,
        "Expected image size: %lu bytes",
        (unsigned long)firmware.size
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    ota_set_state(
        OTA_SERVICE_CONNECTING,
        true,
        ESP_OK,
        "Connecting to firmware server"
    );

    esp_http_client_config_t http_config = {

        .url =
            firmware.firmware_url,

        .timeout_ms =
            OTA_HTTP_TIMEOUT_MS,

        .buffer_size =
            OTA_HTTP_RX_BUFFER,

        .buffer_size_tx =
            OTA_HTTP_TX_BUFFER,

        .crt_bundle_attach =
            esp_crt_bundle_attach,

        .skip_cert_common_name_check =
            false,

        .disable_auto_redirect =
            true,

        .keep_alive_enable =
            false
    };

    esp_https_ota_config_t ota_config = {

        .http_config =
            &http_config,

        .bulk_flash_erase =
            false
    };

    ps_changed = ota_disable_wifi_ps(&previous_ps);
    for (int attempt = 1; attempt <= OTA_CONNECT_ATTEMPTS; ++attempt) {
        ESP_LOGI(TAG, "Firmware connection attempt %d/%d", attempt, OTA_CONNECT_ATTEMPTS);
        ota_log_dns();
        err = esp_https_ota_begin(&ota_config, &handle);
        if (err == ESP_OK) break;
        ESP_LOGW(TAG, "HTTPS OTA begin failed: %s", esp_err_to_name(err));
        handle = NULL; /* begin releases its resources on error */
        if (err != ESP_ERR_HTTP_CONNECT) break;
        if (attempt < OTA_CONNECT_ATTEMPTS) vTaskDelay(pdMS_TO_TICKS(OTA_RETRY_DELAY_MS));
    }

    if (err != ESP_OK) {

        error_message =
            "HTTPS firmware connection failed";

        goto failed;
    }

    /* Read and validate incoming image metadata. */

    esp_app_desc_t incoming = {0};

    err =
        esp_https_ota_get_img_desc(
            handle,
            &incoming
        );

    if (err != ESP_OK) {

        error_message =
            "Cannot read firmware metadata";

        goto failed;
    }

    err =
        ota_validate_image(
            &incoming,
            &firmware
        );

    if (err != ESP_OK) {

        error_message =
            "Firmware compatibility check failed";

        goto failed;
    }

    int image_size =
        esp_https_ota_get_image_size(
            handle
        );

    if (
        image_size > 0 &&
        (uint32_t)image_size !=
            firmware.size
    ) {

        err = ESP_ERR_INVALID_SIZE;

        error_message =
            "Firmware size mismatch";

        goto failed;
    }

    ota_set_state(
        OTA_SERVICE_DOWNLOADING,
        true,
        ESP_OK,
        "Downloading firmware..."
    );

    ota_set_progress(
        0,
        (int32_t)firmware.size,
        0
    );

    int last_logged_progress = -10;

    int downloaded = 0;

    /* =============================================
     * DOWNLOAD AND WRITE FIRMWARE
     * ============================================= */

    while (true) {

        err =
            esp_https_ota_perform(
                handle
            );

        downloaded =
            esp_https_ota_get_image_len_read(
                handle
            );

        if (downloaded < 0) {

            err = ESP_FAIL;

            error_message =
                "Invalid download length";

            goto failed;
        }

        if (
            (uint32_t)downloaded >
            firmware.size
        ) {

            err = ESP_ERR_INVALID_SIZE;

            error_message =
                "Downloaded firmware too large";

            goto failed;
        }

        uint32_t progress =
            (uint32_t)(
                (
                    (uint64_t)downloaded *
                    100U
                ) /
                firmware.size
            );

        /*
         * Do not report 100% until firmware
         * verification and finalization succeed.
         */

        if (progress >= 100U) {

            progress = 99U;
        }

        ota_set_progress(
            downloaded,
            (int32_t)firmware.size,
            (uint8_t)progress
        );

        if (
            (int)progress -
                last_logged_progress >= 10
        ) {

            ESP_LOGI(
                TAG,
                "Download: %lu%% "
                "(%d / %lu bytes)",

                (unsigned long)progress,

                downloaded,

                (unsigned long)firmware.size
            );

            last_logged_progress =
                (int)progress;
        }

        if (err == ESP_OK) {

            break;
        }

        if (
            err !=
            ESP_ERR_HTTPS_OTA_IN_PROGRESS
        ) {

            error_message =
                "Firmware download failed";

            goto failed;
        }

        vTaskDelay(1);
    }

    /* Confirm complete firmware reception. */

    if (
        !esp_https_ota_is_complete_data_received(
            handle
        )
    ) {

        err = ESP_FAIL;

        error_message =
            "Incomplete firmware download";

        goto failed;
    }

    if (
        (uint32_t)downloaded !=
        firmware.size
    ) {

        err = ESP_ERR_INVALID_SIZE;

        error_message =
            "Downloaded firmware size mismatch";

        goto failed;
    }

    /* =============================================
     * VERIFY DOWNLOADED FIRMWARE
     * ============================================= */

    ota_set_state(
        OTA_SERVICE_VERIFYING,
        true,
        ESP_OK,
        "Verifying firmware integrity..."
    );

    ota_set_progress(
        downloaded,
        (int32_t)firmware.size,
        99
    );

    err =
        ota_verify_sha256(
            target,
            firmware.size,
            firmware.sha256
        );

    if (err != ESP_OK) {

        error_message =
            "Firmware SHA-256 verification failed";

        goto failed;
    }

    /*
     * esp_https_ota_finish() validates the image
     * and configures the next boot partition.
     *
     * Never call finish before SHA-256 succeeds.
     */

    err =
        esp_https_ota_finish(
            handle
        );

    handle = NULL;

    if (err != ESP_OK) {

        error_message =
            "Firmware finalization failed";

        goto failed;
    }

    /* =============================================
     * FIRMWARE INSTALLED SUCCESSFULLY
     * ============================================= */

    portENTER_CRITICAL(&s_lock);

    s_status.update_available =
        false;

    s_firmware.update_available =
        false;

    portEXIT_CRITICAL(&s_lock);

    ota_set_progress(
        downloaded,
        (int32_t)firmware.size,
        100
    );

    ota_set_state(
        OTA_SERVICE_SUCCESS,
        true,
        ESP_OK,
        "Update complete. Restarting..."
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "FIRMWARE INSTALLATION COMPLETE"
    );

    ESP_LOGI(
        TAG,
        "New version: %s",
        firmware.version
    );

    ESP_LOGI(
        TAG,
        "SHA-256 verification passed"
    );

    ESP_LOGI(
        TAG,
        "Restarting into new firmware"
    );

    ESP_LOGI(
        TAG,
        "Boot health verification pending"
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    vTaskDelay(
        pdMS_TO_TICKS(
            OTA_RESTART_DELAY_MS
        )
    );

    ota_restore_wifi_ps(ps_changed, previous_ps);
    esp_restart();

    vTaskDelete(NULL);

    return;

failed:

    if (handle != NULL) {

        esp_https_ota_abort(
            handle
        );

        handle = NULL;
    }

    ota_restore_wifi_ps(ps_changed, previous_ps);

    ota_set_failure(
        err,
        error_message
    );

    ota_log_memory(
        "After failed OTA installation"
    );

    vTaskDelete(NULL);
}

/* =====================================================
 * START FIRMWARE INSTALLATION
 *
 * Called only after user presses Install Update.
 * ===================================================== */

esp_err_t ota_service_install_update(void)
{
    esp_err_t err =
        ota_service_init();

    if (err != ESP_OK) {

        return err;
    }

    portENTER_CRITICAL(&s_lock);

    if (
        s_status.running ||
        !s_status.update_available ||
        !s_firmware.valid ||
        !s_firmware.update_available
    ) {

        portEXIT_CRITICAL(&s_lock);

        return ESP_ERR_INVALID_STATE;
    }

    s_status.state =
        OTA_SERVICE_CONNECTING;

    s_status.running = true;

    s_status.progress = 0;

    s_status.bytes_downloaded = 0;

    s_status.total_bytes =
        (int32_t)s_firmware.size;

    s_status.last_error =
        ESP_OK;

    snprintf(
        s_status.message,
        sizeof(s_status.message),
        "Preparing firmware update..."
    );

    portEXIT_CRITICAL(&s_lock);

    BaseType_t result =
        xTaskCreatePinnedToCore(
            ota_install_task,
            "ota_install",
            OTA_TASK_STACK_SIZE,
            NULL,
            OTA_TASK_PRIORITY,
            NULL,
            OTA_TASK_CORE
        );

    if (result != pdPASS) {

        ota_set_failure(
            ESP_ERR_NO_MEM,
            "Cannot create OTA task"
        );

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

/* =====================================================
 * LEGACY OTA URL API
 *
 * Retained for interface compatibility.
 *
 * Arbitrary URLs are no longer accepted.
 * The URL must match the validated manifest.
 * ===================================================== */

esp_err_t ota_service_start(
    const char *url)
{
    if (url == NULL) {

        return ESP_ERR_INVALID_ARG;
    }

    bool allowed;

    portENTER_CRITICAL(&s_lock);

    allowed =
        !s_status.running &&
        s_firmware.valid &&
        s_firmware.update_available &&
        strcmp(
            url,
            s_firmware.firmware_url
        ) == 0;

    portEXIT_CRITICAL(&s_lock);

    if (!allowed) {

        ESP_LOGW(
            TAG,
            "Manual firmware URL rejected"
        );

        return ESP_ERR_INVALID_STATE;
    }

    return ota_service_install_update();
}

/* =====================================================
 * CONFIRM NEW FIRMWARE AFTER HEALTH CHECKS
 * ===================================================== */

esp_err_t ota_service_confirm_boot(void)
{
    const esp_partition_t *running =
        esp_ota_get_running_partition();

    if (running == NULL) {

        return ESP_ERR_NOT_FOUND;
    }

    esp_ota_img_states_t state;

    esp_err_t err =
        esp_ota_get_state_partition(
            running,
            &state
        );

    if (err == ESP_ERR_NOT_FOUND) {

        ESP_LOGI(
            TAG,
            "No pending OTA verification"
        );

        return ESP_OK;
    }

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Cannot read OTA boot state: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    if (
        state ==
        ESP_OTA_IMG_PENDING_VERIFY
    ) {

        ESP_LOGI(
            TAG,
            "Confirming new firmware"
        );

        err =
            esp_ota_mark_app_valid_cancel_rollback();

        if (err == ESP_OK) {

            ESP_LOGI(
                TAG,
                "FIRMWARE HEALTH VERIFIED"
            );

            ESP_LOGI(
                TAG,
                "New firmware marked valid"
            );

        } else {

            ESP_LOGE(
                TAG,
                "Firmware confirmation failed: %s",
                esp_err_to_name(err)
            );
        }

        return err;
    }

    ESP_LOGI(
        TAG,
        "No pending firmware confirmation"
    );

    return ESP_OK;
}

/* =====================================================
 * ROLLBACK TO PREVIOUS VALID FIRMWARE
 * ===================================================== */

esp_err_t ota_service_rollback(void)
{
    if (ota_service_is_running()) {

        return ESP_ERR_INVALID_STATE;
    }

    if (
        !esp_ota_check_rollback_is_possible()
    ) {

        ESP_LOGE(
            TAG,
            "No previous valid firmware "
            "available for rollback"
        );

        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGW(
        TAG,
        "Firmware health check failed"
    );

    ESP_LOGW(
        TAG,
        "Rolling back to previous firmware"
    );

    return
        esp_ota_mark_app_invalid_rollback_and_reboot();
}

/* =====================================================
 * END OF OTA_SERVICE.C
 * ===================================================== */