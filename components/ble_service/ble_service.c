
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

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"

#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

/* ---------------------------------------------------------
 * Configuration
 * --------------------------------------------------------- */

#define DEVICE_NAME         "ESP32_SENSOR"
#define NOTIFY_INTERVAL_MS  1000
#define BLE_PAYLOAD_MAX     20
#define AXIS_COUNT          6

static const char *TAG = "BLE_SERVICE";

static uint8_t s_own_addr_type;

static atomic_uint s_conn_handle =
    BLE_HS_CONN_HANDLE_NONE;

/*
 * Each bit represents the notification subscription
 * state of one sensor characteristic.
 */

static atomic_uint s_notify_mask = 0;

static uint16_t s_axis_handles[AXIS_COUNT];

static TaskHandle_t s_data_task = NULL;

static bool s_started = false;

/* ---------------------------------------------------------
 * Sensor axis identification
 * --------------------------------------------------------- */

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
    {
        AXIS_AX,
        "AX",
        "Accelerometer X"
    },
    {
        AXIS_AY,
        "AY",
        "Accelerometer Y"
    },
    {
        AXIS_AZ,
        "AZ",
        "Accelerometer Z"
    },
    {
        AXIS_GX,
        "GX",
        "Gyroscope X"
    },
    {
        AXIS_GY,
        "GY",
        "Gyroscope Y"
    },
    {
        AXIS_GZ,
        "GZ",
        "Gyroscope Z"
    }
};

/* ---------------------------------------------------------
 * Custom QMI8658 service UUID
 *
 * cdab0000-0000-0000-0000-000000000010
 * --------------------------------------------------------- */

static const ble_uuid128_t s_service_uuid =
    BLE_UUID128_INIT(
        0x10, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Accelerometer X characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_ax_uuid =
    BLE_UUID128_INIT(
        0x11, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Accelerometer Y characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_ay_uuid =
    BLE_UUID128_INIT(
        0x12, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Accelerometer Z characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_az_uuid =
    BLE_UUID128_INIT(
        0x13, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Gyroscope X characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_gx_uuid =
    BLE_UUID128_INIT(
        0x14, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Gyroscope Y characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_gy_uuid =
    BLE_UUID128_INIT(
        0x15, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Gyroscope Z characteristic UUID
 * --------------------------------------------------------- */

static const ble_uuid128_t s_gz_uuid =
    BLE_UUID128_INIT(
        0x16, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0xAB, 0xCD
    );

/* ---------------------------------------------------------
 * Characteristic User Description UUID
 * --------------------------------------------------------- */

static const ble_uuid16_t s_description_uuid =
    BLE_UUID16_INIT(0x2901);

static void ble_advertise(void);

/* ---------------------------------------------------------
 * Obtain latest valid QMI8658 readings
 * --------------------------------------------------------- */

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

/* ---------------------------------------------------------
 * Extract a particular sensor axis
 * --------------------------------------------------------- */

static float ble_get_axis_value(
    const sensor_sample_t *sample,
    sensor_axis_t axis)
{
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

/* ---------------------------------------------------------
 * Format an individual sensor value
 * --------------------------------------------------------- */

static int ble_format_axis(
    char *data,
    size_t data_size,
    const axis_info_t *info,
    const sensor_sample_t *sample)
{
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
        float value = ble_get_axis_value(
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

    if (length < 0 ||
        length >= (int)data_size ||
        length > BLE_PAYLOAD_MAX)
    {
        return -1;
    }

    return length;
}

/* ---------------------------------------------------------
 * GATT characteristic READ callback
 *
 * Each characteristic returns its own sensor value.
 * --------------------------------------------------------- */

static int sensor_access_callback(
    uint16_t conn_handle,
    uint16_t attr_handle,
    struct ble_gatt_access_ctxt *ctxt,
    void *arg)
{
    (void)conn_handle;
    (void)attr_handle;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const axis_info_t *info =
        (const axis_info_t *)arg;

    if (info == NULL ||
        (unsigned int)info->axis >= AXIS_COUNT)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    sensor_sample_t sample;

    bool available =
        ble_get_qmi_sample(&sample);

    char data[BLE_PAYLOAD_MAX + 1];

    int length = ble_format_axis(
        data,
        sizeof(data),
        info,
        available ? &sample : NULL
    );

    if (length < 0)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    int rc = os_mbuf_append(
        ctxt->om,
        data,
        length
    );

    return rc == 0
        ? 0
        : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* ---------------------------------------------------------
 * Characteristic description READ callback
 *
 * UUID 0x2901
 * --------------------------------------------------------- */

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

    int rc = os_mbuf_append(
        ctxt->om,
        info->description,
        strlen(info->description)
    );

    return rc == 0
        ? 0
        : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* ---------------------------------------------------------
 * Accelerometer X description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_ax_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_AX],
    },

    {0}
};

/* ---------------------------------------------------------
 * Accelerometer Y description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_ay_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_AY],
    },

    {0}
};

/* ---------------------------------------------------------
 * Accelerometer Z description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_az_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_AZ],
    },

    {0}
};

/* ---------------------------------------------------------
 * Gyroscope X description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_gx_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_GX],
    },

    {0}
};

/* ---------------------------------------------------------
 * Gyroscope Y description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_gy_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_GY],
    },

    {0}
};

/* ---------------------------------------------------------
 * Gyroscope Z description
 * --------------------------------------------------------- */

static struct ble_gatt_dsc_def s_gz_descriptors[] =
{
    {
        .uuid = &s_description_uuid.u,

        .att_flags = BLE_ATT_F_READ,

        .access_cb = description_access_callback,

        .arg = &s_axis_info[AXIS_GZ],
    },

    {0}
};

/* ---------------------------------------------------------
 * Six independent GATT characteristics
 * --------------------------------------------------------- */

static const struct ble_gatt_chr_def
s_sensor_characteristics[] =
{
    /* Accelerometer X */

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

    /* Accelerometer Y */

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

    /* Accelerometer Z */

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

    /* Gyroscope X */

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

    /* Gyroscope Y */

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

    /* Gyroscope Z */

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

/* ---------------------------------------------------------
 * GATT service definition
 * --------------------------------------------------------- */

static const struct ble_gatt_svc_def s_gatt_services[] =
{
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,

        .uuid = &s_service_uuid.u,

        .characteristics =
            s_sensor_characteristics,
    },

    {0}
};

/* ---------------------------------------------------------
 * Bluetooth GAP event handler
 * --------------------------------------------------------- */

static int ble_gap_event(
    struct ble_gap_event *event,
    void *arg)
{
    (void)arg;

    switch (event->type)
    {
        case BLE_GAP_EVENT_CONNECT:

            if (event->connect.status == 0)
            {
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
            }
            else
            {
                ESP_LOGW(
                    TAG,
                    "Connection failed: %d",
                    event->connect.status
                );

                ble_advertise();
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

            ESP_LOGI(
                TAG,
                "Mobile disconnected"
            );

            ble_advertise();

            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:

            ESP_LOGI(
                TAG,
                "Advertising completed"
            );

            if (atomic_load(&s_conn_handle) ==
                BLE_HS_CONN_HANDLE_NONE)
            {
                ble_advertise();
            }

            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
        {
            if (event->subscribe.conn_handle !=
                atomic_load(&s_conn_handle))
            {
                break;
            }

            for (unsigned int i = 0;
                 i < AXIS_COUNT;
                 i++)
            {
                if (event->subscribe.attr_handle ==
                    s_axis_handles[i])
                {
                    unsigned int bit = 1U << i;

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

                    ESP_LOGI(
                        TAG,
                        "Subscription mask: 0x%02X",
                        atomic_load(&s_notify_mask)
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

/* ---------------------------------------------------------
 * Start Bluetooth advertising
 * --------------------------------------------------------- */

static void ble_advertise(void)
{
    struct ble_hs_adv_fields fields;

    memset(&fields, 0, sizeof(fields));

    fields.flags =
        BLE_HS_ADV_F_DISC_GEN |
        BLE_HS_ADV_F_BREDR_UNSUP;

    fields.name =
        (const uint8_t *)DEVICE_NAME;

    fields.name_len =
        strlen(DEVICE_NAME);

    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);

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

    scan_fields.uuids128_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(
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
        ESP_LOGE(
            TAG,
            "Advertising start failed: %d",
            rc
        );

        return;
    }

    ESP_LOGI(
        TAG,
        "Advertising as %s",
        DEVICE_NAME
    );
}

/* ---------------------------------------------------------
 * NimBLE synchronization callback
 * --------------------------------------------------------- */

static void ble_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Address initialization failed: %d",
            rc
        );

        return;
    }

    rc = ble_hs_id_infer_auto(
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

    ESP_LOGI(
        TAG,
        "NimBLE synchronized"
    );

    for (unsigned int i = 0;
         i < AXIS_COUNT;
         i++)
    {
        ESP_LOGI(
            TAG,
            "%s characteristic handle: %u",
            s_axis_info[i].name,
            s_axis_handles[i]
        );
    }

    ble_advertise();
}

/* ---------------------------------------------------------
 * NimBLE reset callback
 * --------------------------------------------------------- */

static void ble_on_reset(int reason)
{
    atomic_store(
        &s_notify_mask,
        0
    );

    atomic_store(
        &s_conn_handle,
        BLE_HS_CONN_HANDLE_NONE
    );

    ESP_LOGW(
        TAG,
        "NimBLE reset: %d",
        reason
    );
}

/* ---------------------------------------------------------
 * NimBLE host task
 * --------------------------------------------------------- */

static void ble_host_task(void *param)
{
    (void)param;

    ESP_LOGI(
        TAG,
        "NimBLE host task started"
    );

    nimble_port_run();

    nimble_port_freertos_deinit();
}

/* ---------------------------------------------------------
 * Send notification for a particular axis
 * --------------------------------------------------------- */

static bool ble_send_notification(
    uint16_t conn_handle,
    sensor_axis_t axis,
    const char *data)
{
    if (data == NULL ||
        (unsigned int)axis >= AXIS_COUNT)
    {
        return false;
    }

    if (atomic_load(&s_conn_handle) != conn_handle)
    {
        return false;
    }

    unsigned int bit = 1U << axis;

    if (!(atomic_load(&s_notify_mask) & bit))
    {
        return false;
    }

    if (s_axis_handles[axis] == 0)
    {
        return false;
    }

    size_t length = strlen(data);

    if (length == 0 ||
        length > BLE_PAYLOAD_MAX)
    {
        ESP_LOGW(
            TAG,
            "Invalid notification length: %u",
            (unsigned int)length
        );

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
            "Notification buffer allocation failed"
        );

        return false;
    }

    int rc = ble_gatts_notify_custom(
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

/* ---------------------------------------------------------
 * Transmit complete QMI8658 snapshot
 *
 * Each subscribed axis receives its own notification.
 * --------------------------------------------------------- */

static void ble_send_qmi_data(
    uint16_t conn_handle)
{
    sensor_sample_t sample;

    bool available =
        ble_get_qmi_sample(&sample);

    unsigned int sent_count = 0;

    for (unsigned int i = 0;
         i < AXIS_COUNT;
         i++)
    {
        if (atomic_load(&s_conn_handle) !=
            conn_handle)
        {
            break;
        }

        unsigned int bit = 1U << i;

        if (!(atomic_load(&s_notify_mask) & bit))
        {
            continue;
        }

        char data[BLE_PAYLOAD_MAX + 1];

        int length = ble_format_axis(
            data,
            sizeof(data),
            &s_axis_info[i],
            available ? &sample : NULL
        );

        if (length < 0)
        {
            ESP_LOGW(
                TAG,
                "%s formatting failed",
                s_axis_info[i].name
            );

            continue;
        }

        bool sent = ble_send_notification(
            conn_handle,
            s_axis_info[i].axis,
            data
        );

        if (sent)
        {
            sent_count++;
        }

        /*
         * Retain the existing short delay between
         * notifications.
         */

        vTaskDelay(pdMS_TO_TICKS(20));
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

            "QMI sent (%u/6) | "
            "AX:%.2f AY:%.2f AZ:%.2f | "
            "GX:%.2f GY:%.2f GZ:%.2f",

            sent_count,

            (double)sample.accel.x,
            (double)sample.accel.y,
            (double)sample.accel.z,

            (double)sample.gyro.x,
            (double)sample.gyro.y,
            (double)sample.gyro.z
        );
    }
}

/* ---------------------------------------------------------
 * Actual sensor data transmission task
 * --------------------------------------------------------- */

static void ble_data_task(void *param)
{
    (void)param;

    TickType_t last_wake_time =
        xTaskGetTickCount();

    ESP_LOGI(
        TAG,
        "QMI BLE data task started"
    );

    while (1)
    {
        uint16_t conn_handle =
            atomic_load(&s_conn_handle);

        unsigned int notify_mask =
            atomic_load(&s_notify_mask);

        if (
            conn_handle != BLE_HS_CONN_HANDLE_NONE &&
            notify_mask != 0
        )
        {
            ble_send_qmi_data(
                conn_handle
            );
        }

        vTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(NOTIFY_INTERVAL_MS)
        );
    }
}

/* ---------------------------------------------------------
 * Public BLE initialization function
 * --------------------------------------------------------- */

esp_err_t ble_service_start(void)
{
    if (s_started)
    {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(
        TAG,
        "Initializing BLE service"
    );

    ESP_LOGI(
        TAG,
        "Internal heap before BLE: %u bytes",
        (unsigned int)
        heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        )
    );

    esp_err_t ret = nvs_flash_init();

    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "NVS initialization failed: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ret = nimble_port_init();

    if (ret != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "NimBLE initialization failed: %s",
            esp_err_to_name(ret)
        );

        return ret;
    }

    ble_hs_cfg.sync_cb = ble_on_sync;

    ble_hs_cfg.reset_cb = ble_on_reset;

    ble_svc_gap_init();

    ble_svc_gatt_init();

    int rc = ble_svc_gap_device_name_set(
        DEVICE_NAME
    );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "Device name setup failed: %d",
            rc
        );

        nimble_port_deinit();

        return ESP_FAIL;
    }

    rc = ble_gatts_count_cfg(
        s_gatt_services
    );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "GATT count failed: %d",
            rc
        );

        nimble_port_deinit();

        return ESP_FAIL;
    }

    rc = ble_gatts_add_svcs(
        s_gatt_services
    );

    if (rc != 0)
    {
        ESP_LOGE(
            TAG,
            "GATT registration failed: %d",
            rc
        );

        nimble_port_deinit();

        return ESP_FAIL;
    }

    BaseType_t task_result =
        xTaskCreatePinnedToCore(
            ble_data_task,
            "ble_data",
            4096,
            NULL,
            2,
            &s_data_task,
            0
        );

    if (task_result != pdPASS)
    {
        ESP_LOGE(
            TAG,
            "BLE data task creation failed"
        );

        nimble_port_deinit();

        return ESP_ERR_NO_MEM;
    }

    nimble_port_freertos_init(
        ble_host_task
    );

    s_started = true;

    ESP_LOGI(
        TAG,
        "Internal heap after BLE: %u bytes",
        (unsigned int)
        heap_caps_get_free_size(
            MALLOC_CAP_INTERNAL |
            MALLOC_CAP_8BIT
        )
    );

    ESP_LOGI(
        TAG,
        "BLE SERVICE INITIALIZED"
    );

    ESP_LOGI(
        TAG,
        "Data source: QMI8658"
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

    return ESP_OK;
}
