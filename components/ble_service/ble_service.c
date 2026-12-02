#include "ble_service.h"
#include "sensor_service.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdatomic.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/portmacro.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nimble/nimble_npl.h"

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"

#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* =====================================================
 * CONFIGURATION
 * ===================================================== */

#define DEVICE_NAME          "ESP32_SENSOR"

#define NOTIFY_INTERVAL_MS   1000
#define BLE_CONTROL_MS       100
#define BLE_PAYLOAD_MAX      20

#define AXIS_COUNT           6

static const char *TAG = "BLE_SERVICE";

/* =====================================================
 * BLE GLOBAL STATE
 * ===================================================== */

static uint8_t s_own_addr_type;

static atomic_uint s_conn_handle =
    BLE_HS_CONN_HANDLE_NONE;

static atomic_uint s_notify_mask = 0;

static atomic_bool s_enabled = false;
static atomic_bool s_synced = false;
static atomic_bool s_started = false;

static atomic_bool s_advertising = false;

static atomic_bool s_stopping = false;
static uint16_t s_axis_handles[AXIS_COUNT];

/* Bounded, binary-safe UART test mailboxes. No additional task. */
static uint16_t s_rx_handle, s_tx_handle;
static bool s_tx_subscribed;
static portMUX_TYPE s_data_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_rx_data[BLE_DATA_MAX_SIZE];
static uint8_t s_tx_pending[BLE_DATA_MAX_SIZE];
static uint8_t s_tx_last[BLE_DATA_MAX_SIZE];
static size_t s_rx_len, s_tx_pending_len, s_tx_last_len;

static void ble_data_reset(void)
{
    portENTER_CRITICAL(&s_data_lock);
    s_tx_subscribed = false;
    s_rx_len = s_tx_pending_len = s_tx_last_len = 0;
    memset(s_rx_data, 0, sizeof(s_rx_data));
    memset(s_tx_pending, 0, sizeof(s_tx_pending));
    memset(s_tx_last, 0, sizeof(s_tx_last));
    portEXIT_CRITICAL(&s_data_lock);
}

static bool ble_data_connected(void)
{
    return atomic_load(&s_started) && atomic_load(&s_synced) &&
           atomic_load(&s_enabled) && !atomic_load(&s_stopping) &&
           atomic_load(&s_conn_handle) != BLE_HS_CONN_HANDLE_NONE;
}

esp_err_t ble_service_send(const uint8_t *data, size_t length)
{
    if (!data || !length || length > BLE_DATA_MAX_SIZE)
        return ESP_ERR_INVALID_ARG;
    esp_err_t err = ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&s_data_lock);
    if (ble_data_connected() && s_tx_pending_len == 0) {
        memcpy(s_tx_pending, data, length);
        s_tx_pending_len = length;
        err = ESP_OK;
    }
    portEXIT_CRITICAL(&s_data_lock);
    return err;
}

esp_err_t ble_service_receive(uint8_t *data, size_t capacity, size_t *length)
{
    if (!data || !length || !capacity) return ESP_ERR_INVALID_ARG;
    esp_err_t err;
    portENTER_CRITICAL(&s_data_lock);
    *length = s_rx_len;
    if (!ble_data_connected()) err = ESP_ERR_INVALID_STATE;
    else if (!s_rx_len) err = ESP_ERR_NOT_FOUND;
    else if (capacity < s_rx_len) err = ESP_ERR_INVALID_SIZE;
    else {
        memcpy(data, s_rx_data, s_rx_len);
        s_rx_len = 0;
        err = ESP_OK;
    }
    portEXIT_CRITICAL(&s_data_lock);
    return err;
}


/*
 * Replace the dedicated 4096-byte BLE data task
 * with a lightweight NimBLE host callout.
 */

static struct ble_npl_callout s_control_callout;

static bool s_callout_initialized = false;
static atomic_bool s_host_exited = false;
static bool s_port_live = false;
static bool s_host_stopped = false;

static TickType_t s_last_notify_time = 0;

/* =====================================================
 * SENSOR AXIS IDENTIFICATION
 * ===================================================== */

typedef enum
{
    AXIS_AX = 0,
    AXIS_AY,
    AXIS_AZ,
    AXIS_GX,
    AXIS_GY,
    AXIS_GZ

} sensor_axis_t;

typedef struct
{
    sensor_axis_t axis;

    const char *name;

    const char *description;

} axis_info_t;

static axis_info_t s_axis_info[AXIS_COUNT] =
{
    {AXIS_AX, "AX", "Accelerometer X"},
    {AXIS_AY, "AY", "Accelerometer Y"},
    {AXIS_AZ, "AZ", "Accelerometer Z"},

    {AXIS_GX, "GX", "Gyroscope X"},
    {AXIS_GY, "GY", "Gyroscope Y"},
    {AXIS_GZ, "GZ", "Gyroscope Z"}
};

/* =====================================================
 * SERVICE UUID
 * ===================================================== */

static const ble_uuid128_t s_service_uuid =
    BLE_UUID128_INIT(
        0x10, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* =====================================================
 * CHARACTERISTIC UUIDS
 *
 * Original UUIDs preserved.
 * ===================================================== */

static const ble_uuid128_t s_ax_uuid =
    BLE_UUID128_INIT(
        0x11, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_ay_uuid =
    BLE_UUID128_INIT(
        0x12, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_az_uuid =
    BLE_UUID128_INIT(
        0x13, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_gx_uuid =
    BLE_UUID128_INIT(
        0x14, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_gy_uuid =
    BLE_UUID128_INIT(
        0x15, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_gz_uuid =
    BLE_UUID128_INIT(
        0x16, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

static const ble_uuid128_t s_uart_service_uuid =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t s_uart_rx_uuid =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
static const ble_uuid128_t s_uart_tx_uuid =
    BLE_UUID128_INIT(0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0, 0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);

static const ble_uuid16_t s_description_uuid =
    BLE_UUID16_INIT(0x2901);

/* =====================================================
 * FORWARD DECLARATIONS
 * ===================================================== */

static void ble_advertise(void);

static void ble_apply_control(void);

static void ble_control_callback(
    struct ble_npl_event *event
);

static int ble_gap_event(
    struct ble_gap_event *event,
    void *arg
);

/* =====================================================
 * MEMORY DIAGNOSTICS
 * ===================================================== */

static void ble_log_memory(const char *stage)
{
    ESP_LOGI(
        TAG,
        "%s | Internal: %u | Largest: %u | "
        "DMA: %u | PSRAM: %u",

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
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_DMA
        ),

        (unsigned int)heap_caps_get_free_size(
            MALLOC_CAP_SPIRAM |
            MALLOC_CAP_8BIT
        )
    );
}

/* =====================================================
 * GET LATEST QMI8658 SAMPLE
 * ===================================================== */

static bool ble_get_qmi_sample(
    sensor_sample_t *sample)
{
    if (sample == NULL)
    {
        return false;
    }

    sensor_snapshot_t snapshot;

    if (!sensor_service_get_snapshot(&snapshot))
    {
        return false;
    }

    if (snapshot.qmi_status != SENSOR_STATUS_OK)
    {
        return false;
    }

    *sample = snapshot.qmi;

    return true;
}

/* =====================================================
 * EXTRACT SENSOR AXIS
 * ===================================================== */

static float ble_get_axis_value(
    const sensor_sample_t *sample,
    sensor_axis_t axis)
{
    if (sample == NULL)
    {
        return 0.0f;
    }

    switch (axis)
    {
        case AXIS_AX:
            return sample->accel.x;

        case AXIS_AY:
            return sample->accel.y;

        case AXIS_AZ:
            return sample->accel.z;

        case AXIS_GX:
            return sample->gyro.x;

        case AXIS_GY:
            return sample->gyro.y;

        case AXIS_GZ:
            return sample->gyro.z;

        default:
            return 0.0f;
    }
}

/* =====================================================
 * FORMAT SENSOR DATA
 *
 * Original data format preserved.
 *
 * AX:0.23
 * AY:-0.15
 * AZ:0.98
 * ===================================================== */

static int ble_format_axis(
    char *data,
    size_t data_size,
    const axis_info_t *info,
    const sensor_sample_t *sample)
{
    if (
        data == NULL ||
        info == NULL ||
        data_size == 0
    )
    {
        return -1;
    }

    int length;

    if (sample == NULL)
    {
        length = snprintf(
            data,
            data_size,
            "%s:UNAVAILABLE",
            info->name
        );
    }
    else
    {
        float value =
            ble_get_axis_value(
                sample,
                info->axis
            );

        length = snprintf(
            data,
            data_size,
            "%s:%.2f",
            info->name,
            (double)value
        );
    }

    if (
        length < 0 ||
        length >= (int)data_size ||
        length > BLE_PAYLOAD_MAX
    )
    {
        return -1;
    }

    return length;
}

/* =====================================================
 * CHARACTERISTIC READ CALLBACK
 * ===================================================== */

static int sensor_access_callback(
    uint16_t conn_handle,
    uint16_t attr_handle,
    struct ble_gatt_access_ctxt *ctxt,
    void *arg)
{
    (void)conn_handle;
    (void)attr_handle;

    if (!atomic_load(&s_enabled))
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const axis_info_t *info =
        (const axis_info_t *)arg;

    if (
        info == NULL ||
        (unsigned int)info->axis >= AXIS_COUNT
    )
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    sensor_sample_t sample;

    bool available =
        ble_get_qmi_sample(&sample);

    char data[BLE_PAYLOAD_MAX + 1];

    int length =
        ble_format_axis(
            data,
            sizeof(data),
            info,
            available ? &sample : NULL
        );

    if (length < 0)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    int rc =
        os_mbuf_append(
            ctxt->om,
            data,
            length
        );

    return rc == 0
        ? 0
        : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* =====================================================
 * DESCRIPTION READ CALLBACK
 * ===================================================== */

static int description_access_callback(
    uint16_t conn_handle,
    uint16_t attr_handle,
    struct ble_gatt_access_ctxt *ctxt,
    void *arg)
{
    (void)conn_handle;
    (void)attr_handle;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const axis_info_t *info =
        (const axis_info_t *)arg;

    if (info == NULL)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    int rc =
        os_mbuf_append(
            ctxt->om,
            info->description,
            strlen(info->description)
        );

    return rc == 0
        ? 0
        : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* =====================================================
 * CHARACTERISTIC DESCRIPTORS
 * ===================================================== */

static struct ble_gatt_dsc_def s_ax_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_AX],
    },

    {0}
};

static struct ble_gatt_dsc_def s_ay_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_AY],
    },

    {0}
};

static struct ble_gatt_dsc_def s_az_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_AZ],
    },

    {0}
};

static struct ble_gatt_dsc_def s_gx_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_GX],
    },

    {0}
};

static struct ble_gatt_dsc_def s_gy_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_GY],
    },

    {0}
};

static struct ble_gatt_dsc_def s_gz_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb =
            description_access_callback,

        .arg = &s_axis_info[AXIS_GZ],
    },

    {0}
};

/* =====================================================
 * SIX INDEPENDENT GATT CHARACTERISTICS
 * ===================================================== */

static const struct ble_gatt_chr_def
s_sensor_characteristics[] =
{
    {
        .uuid = &s_ax_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_AX],

        .descriptors = s_ax_descriptors,

        .val_handle = &s_axis_handles[AXIS_AX],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {
        .uuid = &s_ay_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_AY],

        .descriptors = s_ay_descriptors,

        .val_handle = &s_axis_handles[AXIS_AY],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {
        .uuid = &s_az_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_AZ],

        .descriptors = s_az_descriptors,

        .val_handle = &s_axis_handles[AXIS_AZ],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {
        .uuid = &s_gx_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_GX],

        .descriptors = s_gx_descriptors,

        .val_handle = &s_axis_handles[AXIS_GX],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {
        .uuid = &s_gy_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_GY],

        .descriptors = s_gy_descriptors,

        .val_handle = &s_axis_handles[AXIS_GY],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {
        .uuid = &s_gz_uuid.u,

        .access_cb = sensor_access_callback,

        .arg = &s_axis_info[AXIS_GZ],

        .descriptors = s_gz_descriptors,

        .val_handle = &s_axis_handles[AXIS_GZ],

        .flags =
            BLE_GATT_CHR_F_READ |
            BLE_GATT_CHR_F_NOTIFY,
    },

    {0}
};

/* =====================================================
 * GATT SERVICE DEFINITION
 * ===================================================== */

/* UART RX writes are echoed unchanged. TX reads return latest sent packet. */
static int uart_access_callback(uint16_t conn_handle, uint16_t attr_handle,
                                struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)arg;
    if (!ble_data_connected() || conn_handle != atomic_load(&s_conn_handle))
        return BLE_ATT_ERR_UNLIKELY;
    uint8_t data[BLE_DATA_MAX_SIZE];
    if (attr_handle == s_rx_handle && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (!len || len > sizeof(data)) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        uint16_t copied = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, data, sizeof(data), &copied) != 0 || copied != len)
            return BLE_ATT_ERR_UNLIKELY;
        portENTER_CRITICAL(&s_data_lock);
        if (s_tx_pending_len || !ble_data_connected()) {
            portEXIT_CRITICAL(&s_data_lock);
            return BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        memcpy(s_rx_data, data, len);
        s_rx_len = len;
        memcpy(s_tx_pending, data, len);
        s_tx_pending_len = len;
        portEXIT_CRITICAL(&s_data_lock);
        ESP_LOGI(TAG, "BLE RX: %u bytes", (unsigned)len);
        ESP_LOG_BUFFER_HEX(TAG, data, len);
        return 0;
    }
    if (attr_handle == s_tx_handle && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        portENTER_CRITICAL(&s_data_lock);
        size_t len = s_tx_last_len;
        memcpy(data, s_tx_last, len);
        portEXIT_CRITICAL(&s_data_lock);
        return os_mbuf_append(ctxt->om, data, len) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

/* Called only in the existing NimBLE host callout. */
static void ble_uart_process_tx(void)
{
    uint8_t data[BLE_DATA_MAX_SIZE];
    size_t len = 0;
    bool subscribed = false;
    uint16_t conn = atomic_load(&s_conn_handle);
    portENTER_CRITICAL(&s_data_lock);
    if (ble_data_connected() && s_tx_pending_len) {
        len = s_tx_pending_len;
        memcpy(data, s_tx_pending, len);
        memcpy(s_tx_last, data, len);
        s_tx_last_len = len;
        s_tx_pending_len = 0;
        subscribed = s_tx_subscribed;
    }
    portEXIT_CRITICAL(&s_data_lock);
    if (!len) return;
    if (!subscribed) {
        ESP_LOGI(TAG, "BLE TX: %u bytes ready for read (not subscribed)", (unsigned)len);
        return;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) {
        ESP_LOGW(TAG, "BLE TX: no notification buffer; read fallback available");
        return;
    }
    int rc = ble_gatts_notify_custom(conn, s_tx_handle, om);
    if (rc) ESP_LOGW(TAG, "BLE TX notification failed: %d; read fallback available", rc);
    else ESP_LOGI(TAG, "BLE TX: %u bytes notification queued", (unsigned)len);
}

static const struct ble_gatt_chr_def s_uart_characteristics[] = {
    {
        .uuid = &s_uart_rx_uuid.u,
        .access_cb = uart_access_callback,
        .val_handle = &s_rx_handle,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
    },
    {
        .uuid = &s_uart_tx_uuid.u,
        .access_cb = uart_access_callback,
        .val_handle = &s_tx_handle,
        .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
    },
    {0}
};

static const struct ble_gatt_svc_def
s_gatt_services[] =
{
    {
        .type =
            BLE_GATT_SVC_TYPE_PRIMARY,

        .uuid =
            &s_service_uuid.u,

        .characteristics =
            s_sensor_characteristics,
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uart_service_uuid.u,
        .characteristics = s_uart_characteristics,
    },
    {0}
};

/* =====================================================
 * BLUETOOTH GAP EVENT HANDLER
 * ===================================================== */

static int ble_gap_event(
    struct ble_gap_event *event,
    void *arg)
{
    (void)arg;

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:

            atomic_store(
                &s_advertising,
                false
            );

            if (event->connect.status == 0)
            {
                ble_data_reset();
                atomic_store(
                    &s_notify_mask,
                    0
                );

                atomic_store(
                    &s_conn_handle,
                    event->connect.conn_handle
                );

                ESP_LOGI(
                    TAG,
                    "Mobile connected"
                );

                ESP_LOGI(
                    TAG,
                    "Connection handle: %u",
                    event->connect.conn_handle
                );

                if (!atomic_load(&s_enabled))
                {
                    ble_gap_terminate(
                        event->connect.conn_handle,
                        BLE_ERR_REM_USER_CONN_TERM
                    );
                }
            }
            else
            {
                ESP_LOGW(
                    TAG,
                    "Connection failed: %d",
                    event->connect.status
                );
            }

            break;

        case BLE_GAP_EVENT_DISCONNECT:

            atomic_store(
                &s_notify_mask,
                0
            );

            atomic_store(
                &s_conn_handle,
                BLE_HS_CONN_HANDLE_NONE
            );

            atomic_store(
                &s_advertising,
                false
            );

            ble_data_reset();
            ESP_LOGI(
                TAG,
                "Mobile disconnected; reason=0x%x", event->disconnect.reason
            );

            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:

            atomic_store(
                &s_advertising,
                false
            );

            ESP_LOGI(
                TAG,
                "Advertising completed"
            );

            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
        {
            if (
                event->subscribe.conn_handle !=
                atomic_load(&s_conn_handle)
            )
            {
                break;
            }

            if (event->subscribe.attr_handle == s_tx_handle) {
                bool enabled = event->subscribe.cur_notify != 0;
                portENTER_CRITICAL(&s_data_lock);
                s_tx_subscribed = enabled;
                portEXIT_CRITICAL(&s_data_lock);
                ESP_LOGI(TAG, "BLE TX notifications: %s", enabled ? "ENABLED" : "DISABLED");
                break;
            }

            for (
                unsigned int i = 0;
                i < AXIS_COUNT;
                i++
            )
            {
                if (
                    event->subscribe.attr_handle ==
                    s_axis_handles[i]
                )
                {
                    unsigned int bit =
                        1U << i;

                    bool enabled =
                        event->subscribe.cur_notify != 0;

                    if (enabled)
                    {
                        atomic_fetch_or(
                            &s_notify_mask,
                            bit
                        );
                    }
                    else
                    {
                        atomic_fetch_and(
                            &s_notify_mask,
                            ~bit
                        );
                    }

                    ESP_LOGI(
                        TAG,
                        "%s notifications: %s",

                        s_axis_info[i].name,

                        enabled
                            ? "ENABLED"
                            : "DISABLED"
                    );

                    break;
                }
            }

            break;
        }

        default:

            break;
    }

    return 0;
}

/* =====================================================
 * START BLUETOOTH ADVERTISING
 * ===================================================== */

static void ble_advertise(void)
{
    if (
        !atomic_load(&s_enabled) ||
        !atomic_load(&s_synced)
    )
    {
        return;
    }

    if (
        atomic_load(&s_conn_handle) !=
        BLE_HS_CONN_HANDLE_NONE
    )
    {
        return;
    }

    if (ble_gap_adv_active())
    {
        atomic_store(
            &s_advertising,
            true
        );

        return;
    }

    struct ble_hs_adv_fields fields;

    memset(
        &fields,
        0,
        sizeof(fields)
    );

    fields.flags =
        BLE_HS_ADV_F_DISC_GEN |
        BLE_HS_ADV_F_BREDR_UNSUP;

    fields.name =
        (const uint8_t *)DEVICE_NAME;

    fields.name_len =
        strlen(DEVICE_NAME);

    fields.name_is_complete = 1;

    int rc =
        ble_gap_adv_set_fields(
            &fields
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Advertising fields failed: %d",
            rc
        );

        return;
    }

    struct ble_hs_adv_fields scan_fields;

    memset(
        &scan_fields,
        0,
        sizeof(scan_fields)
    );

    scan_fields.uuids128 =
        &s_service_uuid;

    scan_fields.num_uuids128 = 1;

    /* UART UUID is discoverable after connection. Keep original scan UUID. */
    scan_fields.uuids128_is_complete = 0;

    rc =
        ble_gap_adv_rsp_set_fields(
            &scan_fields
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Scan response failed: %d",
            rc
        );

        return;
    }

    struct ble_gap_adv_params adv_params;

    memset(
        &adv_params,
        0,
        sizeof(adv_params)
    );

    adv_params.conn_mode =
        BLE_GAP_CONN_MODE_UND;

    adv_params.disc_mode =
        BLE_GAP_DISC_MODE_GEN;

    if (
        !atomic_load(&s_enabled) ||
        !atomic_load(&s_synced)
    )
    {
        return;
    }

    rc = ble_gap_adv_start(
        s_own_addr_type,

        NULL,

        BLE_HS_FOREVER,

        &adv_params,

        ble_gap_event,

        NULL
    );

    if (rc != 0)
    {
        atomic_store(
            &s_advertising,
            false
        );

        ESP_LOGE(
            TAG,
            "Advertising start failed: %d",
            rc
        );

        return;
    }

    atomic_store(
        &s_advertising,
        true
    );

    ESP_LOGI(
        TAG,
        "Advertising as %s",
        DEVICE_NAME
    );
}

/* =====================================================
 * BLUETOOTH ON/OFF CONTROL
 *
 * Executed in NimBLE host context.
 * ===================================================== */

static void ble_apply_control(void)
{
    if (!atomic_load(&s_synced))
    {
        return;
    }

    if (!atomic_load(&s_enabled))
    {
        if (ble_gap_adv_active())
        {
            int rc =
                ble_gap_adv_stop();

            if (
                rc == 0 ||
                rc == BLE_HS_EALREADY
            )
            {
                atomic_store(
                    &s_advertising,
                    false
                );

                ESP_LOGI(
                    TAG,
                    "Advertising stopped"
                );
            }
            else
            {
                ESP_LOGW(
                    TAG,
                    "Advertising stop failed: %d",
                    rc
                );
            }
        }
        else
        {
            atomic_store(
                &s_advertising,
                false
            );
        }

        uint16_t conn_handle =
            atomic_load(&s_conn_handle);

        if (
            conn_handle !=
            BLE_HS_CONN_HANDLE_NONE
        )
        {
            int rc =
                ble_gap_terminate(
                    conn_handle,
                    BLE_ERR_REM_USER_CONN_TERM
                );

            if (rc == 0)
            {
                ESP_LOGI(
                    TAG,
                    "Mobile disconnection requested"
                );
            }
            else if (
                rc != BLE_HS_EALREADY &&
                rc != BLE_HS_ENOTCONN
            )
            {
                ESP_LOGW(
                    TAG,
                    "Disconnect failed: %d",
                    rc
                );
            }
        }

        return;
    }

    if (
        atomic_load(&s_conn_handle) ==
        BLE_HS_CONN_HANDLE_NONE
    )
    {
        if (!atomic_load(&s_advertising) && !ble_gap_adv_active())
        {
            ble_advertise();
        }
    }
}

/* =====================================================
 * SEND INDIVIDUAL SENSOR NOTIFICATION
 * ===================================================== */

static bool ble_send_notification(
    uint16_t conn_handle,
    sensor_axis_t axis,
    const char *data)
{
    if (
        !atomic_load(&s_enabled) ||
        !atomic_load(&s_synced)
    )
    {
        return false;
    }

    if (
        data == NULL ||
        (unsigned int)axis >= AXIS_COUNT
    )
    {
        return false;
    }

    if (
        atomic_load(&s_conn_handle) !=
        conn_handle
    )
    {
        return false;
    }

    unsigned int bit =
        1U << axis;

    if (!(atomic_load(&s_notify_mask) & bit))
    {
        return false;
    }

    if (s_axis_handles[axis] == 0)
    {
        return false;
    }

    size_t length =
        strlen(data);

    if (
        length == 0 ||
        length > BLE_PAYLOAD_MAX
    )
    {
        return false;
    }

    struct os_mbuf *om =
        ble_hs_mbuf_from_flat(
            data,
            length
        );

    if (om == NULL)
    {
        ESP_LOGW(
            TAG,
            "Notification buffer unavailable"
        );

        return false;
    }

    int rc =
        ble_gatts_notify_custom(
            conn_handle,
            s_axis_handles[axis],
            om
        );

    if (rc != 0)
    {
        ESP_LOGW(
            TAG,
            "%s notification failed: %d",
            s_axis_info[axis].name,
            rc
        );

        return false;
    }

    return true;
}

/* =====================================================
 * TRANSMIT QMI8658 SNAPSHOT
 *
 * No blocking task delays inside the host callback.
 * ===================================================== */

static void ble_send_qmi_data(
    uint16_t conn_handle)
{
    sensor_sample_t sample;

    bool available =
        ble_get_qmi_sample(&sample);

    unsigned int sent_count = 0;

    for (
        unsigned int i = 0;
        i < AXIS_COUNT;
        i++
    )
    {
        if (
            !atomic_load(&s_enabled) ||
            !atomic_load(&s_synced)
        )
        {
            break;
        }

        if (
            atomic_load(&s_conn_handle) !=
            conn_handle
        )
        {
            break;
        }

        unsigned int bit =
            1U << i;

        if (
            !(atomic_load(&s_notify_mask) & bit)
        )
        {
            continue;
        }

        char data[BLE_PAYLOAD_MAX + 1];

        int length =
            ble_format_axis(
                data,
                sizeof(data),

                &s_axis_info[i],

                available
                    ? &sample
                    : NULL
            );

        if (length < 0)
        {
            continue;
        }

        bool sent =
            ble_send_notification(
                conn_handle,
                s_axis_info[i].axis,
                data
            );

        if (sent)
        {
            sent_count++;
        }
    }

    if (!available)
    {
        ESP_LOGW(
            TAG,
            "QMI data unavailable"
        );

        return;
    }

    if (sent_count > 0)
    {
        ESP_LOGI(
            TAG,
            "QMI notifications queued: %u/6",
            sent_count
        );
    }
}

/* =====================================================
 * NIMBLE CONTROL CALLOUT
 *
 * Replaces the previous dedicated BLE data task.
 *
 * ON/OFF control: every 100 ms
 * Notifications: every 1000 ms
 * ===================================================== */

static void ble_control_callback(
    struct ble_npl_event *event)
{
    (void)event;

    if (!atomic_load(&s_started) || atomic_load(&s_stopping))
    {
        return;
    }

    if (atomic_load(&s_synced))
    {
        ble_apply_control();
        ble_uart_process_tx();

        TickType_t now =
            xTaskGetTickCount();

        if (
            (TickType_t)(
                now - s_last_notify_time
            ) >=
            pdMS_TO_TICKS(NOTIFY_INTERVAL_MS)
        )
        {
            s_last_notify_time = now;

            uint16_t conn_handle =
                atomic_load(&s_conn_handle);

            unsigned int notify_mask =
                atomic_load(&s_notify_mask);

            if (
                atomic_load(&s_enabled) &&

                conn_handle !=
                    BLE_HS_CONN_HANDLE_NONE &&

                notify_mask != 0
            )
            {
                ble_send_qmi_data(
                    conn_handle
                );
            }
        }
    }

    if (atomic_load(&s_started) && !atomic_load(&s_stopping))
    {
        ble_npl_callout_reset(
            &s_control_callout,

            ble_npl_time_ms_to_ticks32(
                BLE_CONTROL_MS
            )
        );
    }
}

/* =====================================================
 * NIMBLE SYNCHRONIZATION CALLBACK
 * ===================================================== */

static void ble_on_sync(void)
{
    int rc =
        ble_hs_util_ensure_addr(0);

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Address initialization failed: %d",
            rc
        );

        return;
    }

    rc =
        ble_hs_id_infer_auto(
            0,
            &s_own_addr_type
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Address type failed: %d",
            rc
        );

        return;
    }

    atomic_store(
        &s_synced,
        true
    );

    atomic_store(
        &s_advertising,
        false
    );

    s_last_notify_time =
        xTaskGetTickCount();

    ESP_LOGI(
        TAG,
        "NimBLE synchronized"
    );

    for (
        unsigned int i = 0;
        i < AXIS_COUNT;
        i++
    )
    {
        ESP_LOGI(
            TAG,
            "%s characteristic handle: %u",

            s_axis_info[i].name,

            s_axis_handles[i]
        );
    }

    ESP_LOGI(TAG, "UART RX handle: %u, TX handle: %u", s_rx_handle, s_tx_handle);

    if (s_callout_initialized && !atomic_load(&s_stopping))
    {
        ble_npl_callout_reset(
            &s_control_callout,

            ble_npl_time_ms_to_ticks32(
                BLE_CONTROL_MS
            )
        );
    }

    if (atomic_load(&s_enabled))
    {
        ble_advertise();
    }

    ble_log_memory(
        "After NimBLE synchronization"
    );
}

/* =====================================================
 * NIMBLE RESET CALLBACK
 * ===================================================== */

static void ble_on_reset(int reason)
{
    atomic_store(
        &s_synced,
        false
    );

    atomic_store(
        &s_advertising,
        false
    );

    atomic_store(
        &s_notify_mask,
        0
    );

    atomic_store(
        &s_conn_handle,
        BLE_HS_CONN_HANDLE_NONE
    );

    ble_data_reset();
    ESP_LOGW(
        TAG,
        "NimBLE reset: %d",
        reason
    );
}

/* =====================================================
 * NIMBLE HOST TASK
 * ===================================================== */

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    atomic_store(&s_synced, false);
    atomic_store(&s_advertising, false);
    atomic_store(&s_enabled, false);
    atomic_store(&s_notify_mask, 0);
    atomic_store(&s_conn_handle, BLE_HS_CONN_HANDLE_NONE);
    ble_data_reset();
    if (s_callout_initialized) {
        ble_npl_callout_stop(&s_control_callout);
        ble_npl_callout_deinit(&s_control_callout);
        s_callout_initialized = false;
    }
    atomic_store(&s_started, false);
    atomic_store(&s_host_exited, true);
    nimble_port_freertos_deinit();
}

/* =====================================================
 * PUBLIC BLUETOOTH ENABLE/DISABLE
 * ===================================================== */

/* Called only from application control task, never from NimBLE host. */
esp_err_t ble_service_stop(void)
{
    if (!s_port_live) return ESP_OK;
    atomic_store(&s_enabled, false);
    atomic_store(&s_stopping, true);
    if (!s_host_stopped) {
        if (!atomic_load(&s_host_exited)) {
            int rc = nimble_port_stop();
            if (rc != 0) {
                ESP_LOGE(TAG, "NimBLE stop failed: %d", rc);
                return ESP_FAIL;
            }
        }
        s_host_stopped = true;
    }
    for (unsigned i = 0; i < 200 && !atomic_load(&s_host_exited); ++i) {
        vTaskDelay(1);
    }
    if (!atomic_load(&s_host_exited)) return ESP_ERR_TIMEOUT;
    /* Let the host task finish its FreeRTOS cleanup. */
    vTaskDelay(2);
    esp_err_t err = nimble_port_deinit();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE deinit failed: %s", esp_err_to_name(err));
        return err;
    }
    s_port_live = false;
    s_host_stopped = false;
    atomic_store(&s_stopping, false);
    ble_log_memory("After BLE shutdown");
    return ESP_OK;
}

bool ble_service_radio_idle(void)
{
    return !s_port_live;
}

esp_err_t ble_service_set_enabled(bool enabled)
{
    if (!atomic_load(&s_started))
    {
        ESP_LOGW(
            TAG,
            "Bluetooth stack not initialized"
        );

        return ESP_ERR_INVALID_STATE;
    }

    bool previous =
        atomic_exchange(
            &s_enabled,
            enabled
        );

    if (!enabled) ble_data_reset();

    if (previous == enabled)
    {
        return ESP_OK;
    }

    ESP_LOGI(
        TAG,
        "Bluetooth requested: %s",

        enabled
            ? "ON"
            : "OFF"
    );

    /*
     * The NimBLE host callout processes the
     * request without blocking the GUI task.
     */

    return ESP_OK;
}

/* =====================================================
 * PUBLIC BLUETOOTH STATUS
 *
 * Only read cached atomic state.
 *
 * No direct GAP calls from the GUI task.
 * ===================================================== */

esp_err_t ble_service_get_status(
    ble_status_t *status)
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

    status->enabled =
        atomic_load(&s_enabled);

    if (!atomic_load(&s_started))
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (!atomic_load(&s_synced))
    {
        /*
         * The stack has started, but is not
         * synchronized yet.
         */

        return ESP_OK;
    }

    status->advertising =
        atomic_load(&s_advertising);

    status->connected =
        atomic_load(&s_conn_handle) !=
        BLE_HS_CONN_HANDLE_NONE;

    status->notify_mask =
        atomic_load(&s_notify_mask);

    status->notifying =
        status->enabled &&

        status->connected &&

        status->notify_mask != 0;

    return ESP_OK;
}

/* =====================================================
 * PUBLIC BLE INITIALIZATION
 * ===================================================== */

esp_err_t ble_service_start(void)
{
    if (s_port_live || atomic_load(&s_started))
    {
        return ESP_ERR_INVALID_STATE;
    }
    atomic_store(&s_stopping, false);
    atomic_store(&s_host_exited, false);
    s_host_stopped = false;

    ESP_LOGI(
        TAG,
        "Initializing optimized BLE service"
    );

    ble_log_memory(
        "Before BLE initialization"
    );

    /*
     * Bluetooth defaults to OFF.
     *
     * Advertising starts when the user turns
     * Bluetooth ON.
     */

    atomic_store(
        &s_enabled,
        false
    );

    atomic_store(
        &s_synced,
        false
    );

    atomic_store(
        &s_advertising,
        false
    );

    atomic_store(
        &s_notify_mask,
        0
    );

    atomic_store(
        &s_conn_handle,
        BLE_HS_CONN_HANDLE_NONE
    );

    memset(
        s_axis_handles,
        0,
        sizeof(s_axis_handles)
    );

    s_rx_handle = s_tx_handle = 0;
    ble_data_reset();

    /* Initialize NVS without erasing Wi-Fi credentials. */

    esp_err_t ret =
        nvs_flash_init();

    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "NVS initialization failed: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    /* Initialize controller and NimBLE host. */

    ret =
        nimble_port_init();

    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "NimBLE initialization failed: %s",
            esp_err_to_name(ret)
        );

        ble_log_memory(
            "BLE initialization failure"
        );

        return ret;
    }

    s_port_live = true;
    ble_hs_cfg.sync_cb =
        ble_on_sync;

    ble_hs_cfg.reset_cb =
        ble_on_reset;

    ble_svc_gap_init();

    ble_svc_gatt_init();

    /* Preserve the original device name. */

    int rc =
        ble_svc_gap_device_name_set(
            DEVICE_NAME
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Device name setup failed: %d",
            rc
        );

        if (nimble_port_deinit() == ESP_OK) s_port_live = false;
        else { s_host_stopped = true; atomic_store(&s_host_exited, true); }

        return ESP_FAIL;
    }

    /* Register original sensor service and UART service. */

    rc =
        ble_gatts_count_cfg(
            s_gatt_services
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "GATT count failed: %d",
            rc
        );

        if (nimble_port_deinit() == ESP_OK) s_port_live = false;
        else { s_host_stopped = true; atomic_store(&s_host_exited, true); }

        return ESP_FAIL;
    }

    rc =
        ble_gatts_add_svcs(
            s_gatt_services
        );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "GATT registration failed: %d",
            rc
        );

        if (nimble_port_deinit() == ESP_OK) s_port_live = false;
        else { s_host_stopped = true; atomic_store(&s_host_exited, true); }

        return ESP_FAIL;
    }

    /* =================================================
     * CREATE HOST CALLOUT INSTEAD OF BLE DATA TASK
     * ================================================= */

    ble_npl_callout_init(
        &s_control_callout,

        nimble_port_get_dflt_eventq(),

        ble_control_callback,

        NULL
    );

    s_callout_initialized = true;

    /*
     * Check the remaining memory before attempting
     * to create the NimBLE host task.
     */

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

    size_t host_stack_size =
        CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE;

    if (
        internal_free <
            host_stack_size + 4096U ||

        largest_internal <
            host_stack_size + 512U
    )
    {
        ESP_LOGE(
            TAG,
            "Insufficient RAM for NimBLE host task"
        );

        ble_npl_callout_deinit(
            &s_control_callout
        );

        s_callout_initialized = false;

        if (nimble_port_deinit() == ESP_OK) s_port_live = false;
        else { s_host_stopped = true; atomic_store(&s_host_exited, true); }

        return ESP_ERR_NO_MEM;
    }

    atomic_store(
        &s_started,
        true
    );

    /*
     * Use the return-valued startup API instead
     * of the wrapper that previously aborted.
     */

    ret =
        esp_nimble_enable(
            ble_host_task
        );

    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "NimBLE host startup failed: %s",
            esp_err_to_name(ret)
        );

        atomic_store(
            &s_started,
            false
        );

        ble_npl_callout_deinit(
            &s_control_callout
        );

        s_callout_initialized = false;

        if (nimble_port_deinit() == ESP_OK) s_port_live = false;
        else { s_host_stopped = true; atomic_store(&s_host_exited, true); }

        return ret;
    }

    ble_log_memory(
        "After BLE initialization"
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "BLE SERVICE INITIALIZED"
    );

    ESP_LOGI(
        TAG,
        "Device name: %s",
        DEVICE_NAME
    );

    ESP_LOGI(
        TAG,
        "Bluetooth default: OFF"
    );

    ESP_LOGI(
        TAG,
        "Dedicated BLE data task removed"
    );

    ESP_LOGI(
        TAG,
        "NimBLE event callout enabled"
    );

    ESP_LOGI(
        TAG,
        "Sensor characteristics: %d",
        AXIS_COUNT
    );

    ESP_LOGI(
        TAG,
        "Notification interval: %d ms",
        NOTIFY_INTERVAL_MS
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    return ESP_OK;
}

/* =====================================================
 * END OF BLE_SERVICE.C
 * ===================================================== */