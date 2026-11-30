#include "app.h"
#include "app_state.h"

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_err.h"

#include "board.h"
#include "display.h"
#include "ui.h"
#include "sensor_service.h"
#include "i2c_scanner.h"
#include "speaker_test.h"
#include "voice_recognition.h"
#include "ble_service.h"

/* =====================================================
 * APPLICATION CONFIGURATION
 * ===================================================== */

#define APP_GUI_TASK_STACK_SIZE   16384
#define APP_GUI_TASK_PRIORITY     4
#define APP_GUI_TASK_CORE         0

#define APP_GUI_PERIOD_MS         20
#define APP_SENSOR_REFRESH_MS     200

#define APP_AUDIO_TASK_STACK_SIZE 4096
#define APP_AUDIO_TASK_PRIORITY   5
#define APP_AUDIO_TASK_CORE       1

#define APP_AUDIO_QUEUE_LENGTH    1
#define APP_VOICE_QUEUE_LENGTH    1

#define AUDIO_COOLDOWN_MS         400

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

/* =====================================================
 * AUDIO TASK
 * ===================================================== */

static void app_audio_task(void *arg)
{
    (void)arg;

    app_voice_t voice;

    ESP_LOGI(
        TAG,
        "Audio task started"
    );

    while (1) {

        if (xQueueReceive(
                s_audio_queue,
                &voice,
                portMAX_DELAY
            ) != pdTRUE) {

            continue;
        }

        voice_recognition_pause();

        ESP_LOGI(
            TAG,
            "Speaker active"
        );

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

        voice_recognition_resume();

        atomic_store(
            &s_audio_busy,
            false
        );

        ESP_LOGI(
            TAG,
            "Speaker finished; microphone enabled"
        );
    }
}

/* =====================================================
 * REQUEST RECORDED VOICE RESPONSE
 * ===================================================== */

static void app_request_voice(app_voice_t voice)
{
    if (s_audio_queue == NULL) {

        ESP_LOGW(
            TAG,
            "Audio queue unavailable"
        );

        return;
    }

    bool expected = false;

    if (!atomic_compare_exchange_strong(
            &s_audio_busy,
            &expected,
            true
        )) {

        ESP_LOGW(
            TAG,
            "Speaker busy; overlapping response skipped"
        );

        return;
    }

    voice_recognition_pause();

    if (s_voice_queue != NULL) {

        xQueueReset(s_voice_queue);
    }

    if (xQueueSend(
            s_audio_queue,
            &voice,
            0
        ) != pdTRUE) {

        ESP_LOGW(
            TAG,
            "Audio queue send failed"
        );

        voice_recognition_resume();

        atomic_store(
            &s_audio_busy,
            false
        );
    }
}

/* =====================================================
 * SHOW CURRENT SCREEN
 * ===================================================== */

static void app_show_current_screen(void)
{
    switch (s_current_state) {

        case APP_STATE_HOME:

            ui_show_home();

            break;

        case APP_STATE_SENSOR_MENU:

            ui_show_menu();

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

    s_current_state = new_state;

    app_show_current_screen();
}

/* =====================================================
 * COMMON TOUCH AND VOICE NAVIGATION
 * ===================================================== */

static void app_handle_navigation(ui_event_t event)
{
    switch (event) {

        case UI_EVENT_START:

            if (s_current_state ==
                APP_STATE_HOME) {

                app_set_state(
                    APP_STATE_SENSOR_MENU
                );

                app_request_voice(
                    APP_VOICE_STARTED
                );
            }

            break;

        case UI_EVENT_QMI:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_set_state(
                    APP_STATE_QMI
                );

                app_request_voice(
                    APP_VOICE_QMI
                );
            }

            break;

        case UI_EVENT_BMP:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_set_state(
                    APP_STATE_BMP
                );

                app_request_voice(
                    APP_VOICE_BMP
                );
            }

            break;

        case UI_EVENT_MAX:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_set_state(
                    APP_STATE_MAX
                );

                app_request_voice(
                    APP_VOICE_MAX
                );
            }

            break;

        case UI_EVENT_BLUETOOTH:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_set_state(
                    APP_STATE_BLUETOOTH
                );

                ESP_LOGI(
                    TAG,
                    "Bluetooth screen opened"
                );
            }

            break;

        case UI_EVENT_BACK:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_set_state(
                    APP_STATE_HOME
                );

            } else if (

                s_current_state == APP_STATE_QMI ||

                s_current_state == APP_STATE_BMP ||

                s_current_state == APP_STATE_MAX ||

                s_current_state == APP_STATE_BLUETOOTH

            ) {

                app_set_state(
                    APP_STATE_SENSOR_MENU
                );
            }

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
 * TOUCHSCREEN EVENT HANDLER
 * ===================================================== */

static void app_ui_event_handler(
    ui_event_t event,
    void *user_data)
{
    (void)user_data;

    ESP_LOGI(
        TAG,
        "TOUCHSCREEN EVENT: %d",
        (int)event
    );

    app_handle_navigation(event);
}

/* =====================================================
 * VOICE RECOGNITION CALLBACK
 * ===================================================== */

static void app_voice_command_callback(
    voice_command_t command,
    void *user_data)
{
    (void)user_data;

    if (s_voice_queue == NULL) {

        return;
    }

    if (atomic_load(&s_audio_busy) ||
        voice_recognition_is_paused()) {

        return;
    }

    if (xQueueSend(
            s_voice_queue,
            &command,
            0
        ) != pdTRUE) {

        ESP_LOGW(
            TAG,
            "Voice queue busy"
        );
    }
}

/* =====================================================
 * HANDLE VOICE COMMANDS IN GUI TASK
 * ===================================================== */

static void app_handle_voice_command(
    voice_command_t command)
{
    if (atomic_load(&s_audio_busy) ||
        voice_recognition_is_paused()) {

        return;
    }

    ESP_LOGI(
        TAG,
        "VOICE EVENT: %d",
        (int)command
    );

    switch (command) {

        case VOICE_COMMAND_START:

            if (s_current_state ==
                APP_STATE_HOME) {

                app_handle_navigation(
                    UI_EVENT_START
                );

            } else {

                ESP_LOGI(
                    TAG,
                    "START ignored on current screen"
                );
            }

            break;

        case VOICE_COMMAND_QMI:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_handle_navigation(
                    UI_EVENT_QMI
                );
            }

            break;

        case VOICE_COMMAND_MAX:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_handle_navigation(
                    UI_EVENT_MAX
                );
            }

            break;

        case VOICE_COMMAND_BMP:

            if (s_current_state ==
                APP_STATE_SENSOR_MENU) {

                app_handle_navigation(
                    UI_EVENT_BMP
                );
            }

            break;

        case VOICE_COMMAND_BACK:

            app_handle_navigation(
                UI_EVENT_BACK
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
 * QMI8658 STRUCTURED UPDATE
 * ===================================================== */

static void app_update_qmi(
    const sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL ||
        snapshot->qmi_status != SENSOR_STATUS_OK) {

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
 * BMP280 STRUCTURED UPDATE
 * ===================================================== */

static void app_update_bmp(
    const sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL ||
        snapshot->bmp_status != SENSOR_STATUS_OK) {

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
 * MAX30100 STRUCTURED UPDATE
 * ===================================================== */

static void app_update_max(
    const sensor_snapshot_t *snapshot)
{
    if (snapshot == NULL ||
        snapshot->max_status != SENSOR_STATUS_OK) {

        ui_set_max_values(
            false,
            0,
            0
        );

        return;
    }

    /* Pass actual raw optical readings directly */

    ui_set_max_values(
        true,
        snapshot->max.red,
        snapshot->max.ir
    );
}

/* =====================================================
 * REFRESH ACTIVE SENSOR SCREEN
 * ===================================================== */

static void app_refresh_sensor_screen(void)
{
    if (s_current_state != APP_STATE_QMI &&
        s_current_state != APP_STATE_BMP &&
        s_current_state != APP_STATE_MAX) {

        return;
    }

    sensor_snapshot_t snapshot;

    /* Handle unavailable sensor snapshots */

    if (!sensor_service_get_snapshot(&snapshot)) {

        switch (s_current_state) {

            case APP_STATE_QMI:

                app_update_qmi(NULL);

                break;

            case APP_STATE_BMP:

                app_update_bmp(NULL);

                break;

            case APP_STATE_MAX:

                app_update_max(NULL);

                break;

            default:

                break;
        }

        return;
    }

    /* Update only the currently visible sensor page */

    switch (s_current_state) {

        case APP_STATE_QMI:

            app_update_qmi(&snapshot);

            break;

        case APP_STATE_BMP:

            app_update_bmp(&snapshot);

            break;

        case APP_STATE_MAX:

            app_update_max(&snapshot);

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

    TickType_t last_refresh = 0;

    const TickType_t refresh_ticks =
        pdMS_TO_TICKS(APP_SENSOR_REFRESH_MS);

    ESP_LOGI(
        TAG,
        "GUI task started"
    );

    while (1) {

        voice_command_t command;

        /* Process queued voice commands */

        if (s_voice_queue != NULL) {

            if (xQueueReceive(
                    s_voice_queue,
                    &command,
                    0
                ) == pdTRUE) {

                app_handle_voice_command(
                    command
                );
            }
        }

        /* Refresh sensor values every 200 ms */

        TickType_t now =
            xTaskGetTickCount();

        if ((now - last_refresh) >= refresh_ticks) {

            last_refresh = now;

            app_refresh_sensor_screen();
        }

        /* LVGL and touchscreen processing */

        display_handler();

        vTaskDelay(
            pdMS_TO_TICKS(APP_GUI_PERIOD_MS)
        );
    }
}

/* =====================================================
 * APPLICATION INITIALIZATION
 * ===================================================== */

void app_init(void)
{
    ESP_LOGI(
        TAG,
        "Starting NEXUS Sensor Hub"
    );

    /* STEP 1: Initialize board */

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

        return;
    }

    /* STEP 2: Scan I2C bus */

    ESP_LOGI(
        TAG,
        "Scanning I2C bus"
    );

    esp_err_t scan_result =
        i2c_scanner_scan(bus);

    if (scan_result != ESP_OK) {

        ESP_LOGW(
            TAG,
            "I2C scan error: %s",
            esp_err_to_name(scan_result)
        );
    }

    /* STEP 3: Initialize display */

    ESP_ERROR_CHECK(
        display_init(bus)
    );

    /* STEP 4: Initialize all six UI screens */

    ESP_ERROR_CHECK(
        ui_init()
    );

    ui_register_event_callback(
        app_ui_event_handler,
        NULL
    );

    s_current_state = APP_STATE_HOME;

    app_show_current_screen();

    /* STEP 5: Initialize sensor service */

    esp_err_t sensor_result =
        sensor_service_init(bus);

    if (sensor_result != ESP_OK) {

        ESP_LOGW(
            TAG,
            "Sensor service error: %s",
            esp_err_to_name(sensor_result)
        );
    }

    /* STEP 6: Create audio queue */

    s_audio_queue = xQueueCreate(
        APP_AUDIO_QUEUE_LENGTH,
        sizeof(app_voice_t)
    );

    /* STEP 7: Create voice queue */

    s_voice_queue = xQueueCreate(
        APP_VOICE_QUEUE_LENGTH,
        sizeof(voice_command_t)
    );

    if (s_voice_queue == NULL) {

        ESP_LOGE(
            TAG,
            "Voice queue creation failed"
        );
    }

    /* STEP 8: Start audio task */

    if (s_audio_queue != NULL) {

        BaseType_t result =
            xTaskCreatePinnedToCore(
                app_audio_task,
                "app_audio_task",
                APP_AUDIO_TASK_STACK_SIZE,
                NULL,
                APP_AUDIO_TASK_PRIORITY,
                NULL,
                APP_AUDIO_TASK_CORE
            );

        if (result != pdPASS) {

            ESP_LOGE(
                TAG,
                "Audio task creation failed"
            );

            vQueueDelete(
                s_audio_queue
            );

            s_audio_queue = NULL;
        }

    } else {

        ESP_LOGE(
            TAG,
            "Audio queue creation failed"
        );
    }

    /* STEP 9: Start GUI task */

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
            "GUI task creation failed"
        );

        return;
    }

    /* STEP 10: Start offline voice recognition */

    if (s_voice_queue != NULL) {

        esp_err_t voice_result =
            voice_recognition_start(
                app_voice_command_callback,
                NULL
            );

        if (voice_result == ESP_OK) {

            ESP_LOGI(
                TAG,
                "Voice recognition started"
            );

        } else {

            ESP_LOGW(
                TAG,
                "Voice recognition failed: %s",
                esp_err_to_name(voice_result)
            );
        }
    }

    /* STEP 11: Start Bluetooth Low Energy service */

    ESP_LOGI(
        TAG,
        "Starting Bluetooth Low Energy service"
    );

    esp_err_t ble_result =
        ble_service_start();

    if (ble_result == ESP_OK) {

        ESP_LOGI(
            TAG,
            "BLE service started successfully"
        );

    } else {

        ESP_LOGW(
            TAG,
            "BLE service failed: %s",
            esp_err_to_name(ble_result)
        );
    }

    ESP_LOGI(
        TAG,
        "NEXUS Sensor Hub initialized successfully"
    );
}