#include "microphone.h"

#include <stdint.h>
#include <stddef.h>
#include <inttypes.h>

#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

/* ================= MICROPHONE CONFIGURATION ================= */

#define MIC_WS    GPIO_NUM_2
#define MIC_BCLK  GPIO_NUM_15
#define MIC_DIN   GPIO_NUM_39

#define MIC_SAMPLE_RATE    16000
#define MIC_BLOCK_SAMPLES  256

static const char *TAG = "MICROPHONE";

static TaskHandle_t s_mic_task = NULL;

/* ================= MICROPHONE TEST TASK ================= */

static void microphone_task(void *arg)
{
    (void)arg;

    i2s_chan_handle_t rx = NULL;

    /* Configure I2S controller 1 for microphone input */

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_1,
            I2S_ROLE_MASTER
        );

    esp_err_t err = i2s_new_channel(
        &chan_cfg,
        NULL,
        &rx
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "I2S RX creation failed: %s",
            esp_err_to_name(err)
        );

        goto done;
    }

    /* Configure microphone audio format */

    i2s_std_config_t std_cfg = {

        .clk_cfg =
            I2S_STD_CLK_DEFAULT_CONFIG(
                MIC_SAMPLE_RATE
            ),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT,
                I2S_SLOT_MODE_MONO
            ),

        .gpio_cfg = {

            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_BCLK,
            .ws = MIC_WS,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_DIN
        }
    };

    /* Initialize I2S standard mode */

    err = i2s_channel_init_std_mode(
        rx,
        &std_cfg
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "I2S RX initialization failed: %s",
            esp_err_to_name(err)
        );

        goto done;
    }

    /* Enable microphone input */

    err = i2s_channel_enable(rx);

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "I2S RX enable failed: %s",
            esp_err_to_name(err)
        );

        goto done;
    }

    ESP_LOGI(TAG, "Microphone started");

    ESP_LOGI(
        TAG,
        "Speak near the board to test sound levels"
    );

    int32_t samples[MIC_BLOCK_SAMPLES];

    uint32_t blocks = 0;

    /* ================= READ MICROPHONE ================= */

    while (1) {

        size_t bytes_read = 0;

        /*
         * ESP-IDF I2S read timeout is specified
         * in milliseconds.
         */

        err = i2s_channel_read(
            rx,
            samples,
            sizeof(samples),
            &bytes_read,
            1000
        );

        if (err != ESP_OK) {

            ESP_LOGW(
                TAG,
                "Microphone read failed: %s",
                esp_err_to_name(err)
            );

            vTaskDelay(pdMS_TO_TICKS(100));

            continue;
        }

        size_t count =
            bytes_read / sizeof(int32_t);

        if (count == 0) {

            continue;
        }

        uint64_t total = 0;

        uint32_t peak = 0;

        /* Calculate microphone sound level */

        for (size_t i = 0; i < count; i++) {

            int32_t value =
                samples[i] >> 16;

            int64_t magnitude = value;

            if (magnitude < 0) {

                magnitude = -magnitude;
            }

            total += (uint32_t)magnitude;

            if ((uint32_t)magnitude > peak) {

                peak = (uint32_t)magnitude;
            }
        }

        blocks++;

        /* Periodically print sound level */

        if (blocks >= 16) {

            uint32_t average =
                (uint32_t)(total / count);

            ESP_LOGI(
                TAG,
                "Sound level: %" PRIu32
                " | Peak: %" PRIu32,
                average,
                peak
            );

            blocks = 0;
        }
    }

/* ================= CLEANUP ================= */

done:

    if (rx != NULL) {

        i2s_channel_disable(rx);

        i2s_del_channel(rx);
    }

    s_mic_task = NULL;

    vTaskDelete(NULL);
}

/* ================= PUBLIC FUNCTION ================= */

esp_err_t microphone_start_test(void)
{
    if (s_mic_task != NULL) {

        return ESP_OK;
    }

    BaseType_t result = xTaskCreate(
        microphone_task,
        "microphone_task",
        4096,
        NULL,
        3,
        &s_mic_task
    );

    if (result != pdPASS) {

        s_mic_task = NULL;

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}