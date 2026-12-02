#ifndef OTA_SERVICE_H
#define OTA_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =====================================================
 * OTA SERVER CONFIGURATION
 * ===================================================== */

#define OTA_MANIFEST_URL \
    "https://raw.githubusercontent.com/sridharkbd3-star/NEXUS-Firmware-OTA/refs/heads/main/version.json"

#define OTA_DEVICE_NAME             "NEXUS"

#define OTA_CHIP_NAME               "esp32s3"

#define OTA_SERVICE_URL_MAX_SIZE    512

#define OTA_VERSION_MAX_SIZE        32

#define OTA_RELEASE_NOTES_MAX_SIZE  256

#define OTA_SHA256_MAX_SIZE         65

#define OTA_MANIFEST_MAX_SIZE       4096

#define OTA_MESSAGE_MAX_SIZE        160

#define OTA_MAX_FIRMWARE_SIZE       (4U * 1024U * 1024U)

/* =====================================================
 * OTA SERVICE STATES
 * ===================================================== */

typedef enum
{
    OTA_SERVICE_IDLE = 0,

    OTA_SERVICE_CONNECTING,

    OTA_SERVICE_DOWNLOADING,

    OTA_SERVICE_VERIFYING,

    OTA_SERVICE_SUCCESS,

    OTA_SERVICE_FAILED,

    /* GitHub firmware discovery states */

    OTA_SERVICE_CHECKING,

    OTA_SERVICE_UPDATE_AVAILABLE,

    OTA_SERVICE_UP_TO_DATE

} ota_service_state_t;

/* =====================================================
 * FIRMWARE INFORMATION
 *
 * Information retrieved from GitHub version.json.
 * ===================================================== */

typedef struct
{
    bool valid;

    bool update_available;

    char version[OTA_VERSION_MAX_SIZE];

    char firmware_url[OTA_SERVICE_URL_MAX_SIZE];

    uint32_t size;

    char sha256[OTA_SHA256_MAX_SIZE];

    char release_notes[OTA_RELEASE_NOTES_MAX_SIZE];

} ota_firmware_info_t;

/* =====================================================
 * OTA SERVICE STATUS
 * ===================================================== */

typedef struct
{
    ota_service_state_t state;

    bool running;

    int32_t bytes_downloaded;

    int32_t total_bytes;

    uint8_t progress;

    esp_err_t last_error;

    /* Firmware version information */

    bool update_available;

    char current_version[OTA_VERSION_MAX_SIZE];

    char latest_version[OTA_VERSION_MAX_SIZE];

    char release_notes[OTA_RELEASE_NOTES_MAX_SIZE];

    char message[OTA_MESSAGE_MAX_SIZE];

} ota_service_status_t;

/* =====================================================
 * INITIALIZATION
 * ===================================================== */

/*
 * Initialize OTA service and retrieve the installed
 * firmware version.
 */

esp_err_t ota_service_init(void);

/* =====================================================
 * FIRMWARE DISCOVERY
 * ===================================================== */

/*
 * Start an asynchronous HTTPS request to GitHub.
 *
 * Download version.json, validate the manifest and
 * compare the available firmware version with the
 * currently installed firmware version.
 */

esp_err_t ota_service_check_for_update(void);

/*
 * Check whether a valid newer firmware is available.
 */

bool ota_service_is_update_available(void);

/*
 * Retrieve the currently installed firmware version.
 */

esp_err_t ota_service_get_current_version(
    char *version,
    size_t version_size
);

/*
 * Retrieve the validated firmware information
 * obtained from GitHub.
 */

esp_err_t ota_service_get_firmware_info(
    ota_firmware_info_t *info
);

/* =====================================================
 * FIRMWARE INSTALLATION
 * ===================================================== */

/*
 * Install the firmware discovered through GitHub.
 *
 * Installation must only start after user confirmation.
 */

esp_err_t ota_service_install_update(void);

/*
 * Existing URL-based OTA download interface.
 *
 * Retained for compatibility with our existing
 * OTA implementation.
 *
 * The redesigned touchscreen will use
 * ota_service_install_update() instead.
 */

esp_err_t ota_service_start(const char *url);

/* =====================================================
 * STATUS AND PROGRESS
 * ===================================================== */

/*
 * Retrieve the latest OTA service status.
 */

esp_err_t ota_service_get_status(
    ota_service_status_t *status
);

/*
 * Returns true while checking, downloading,
 * verifying or completing an OTA operation.
 */

bool ota_service_is_running(void);

/* =====================================================
 * BOOT VALIDATION AND ROLLBACK
 * ===================================================== */

/*
 * Confirm the newly installed firmware after
 * application startup diagnostics pass.
 */

esp_err_t ota_service_confirm_boot(void);

/*
 * Reject the current firmware and attempt to
 * restore the previous valid application.
 */

esp_err_t ota_service_rollback(void);

#ifdef __cplusplus
}
#endif

#endif /* OTA_SERVICE_H */