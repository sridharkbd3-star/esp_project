#include "speaker_test.h"

/* Existing recorded audio */

#include "started_audio.h"
#include "opened_qmi_audio.h"
#include "opened_max_audio.h"
#include "opened_bmp_audio.h"

#include <math.h>
#include <stdint.h>
#include <stddef.h>

#include "driver/i2s_std.h"

#include "esp_log.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

/* Previously working speaker configuration */

#define SPEAKER_BCLK GPIO_NUM_48
#define SPEAKER_WS   GPIO_NUM_38
#define SPEAKER_DOUT GPIO_NUM_47

#define SAMPLE_RATE  16000

#define TONE_HZ      660
#define TONE_MS      400

#define BLOCK_FRAMES 256

#define AUDIO_TIMEOUT_MS 1000

static const char *TAG = "SPEAKER_TEST";

static StaticSemaphore_t s_speaker_mutex_buffer;

static SemaphoreHandle_t s_speaker_mutex = NULL;

static portMUX_TYPE s_speaker_mutex_init_lock =
    portMUX_INITIALIZER_UNLOCKED;

/* ---------------------------------------------------------
 * Speaker mutex
 * --------------------------------------------------------- */

static SemaphoreHandle_t speaker_get_mutex(void)
{
    portENTER_CRITICAL(
        &s_speaker_mutex_init_lock
    );

    if (s_speaker_mutex == NULL) {

        s_speaker_mutex =
            xSemaphoreCreateMutexStatic(
                &s_speaker_mutex_buffer
            );
    }

    SemaphoreHandle_t mutex = s_speaker_mutex;

    portEXIT_CRITICAL(
        &s_speaker_mutex_init_lock
    );

    return mutex;
}

/* ---------------------------------------------------------
 * Open speaker
 * --------------------------------------------------------- */

static esp_err_t speaker_open(
    i2s_chan_handle_t *tx)
{
    *tx = NULL;

    /*
     * Restore the original working default
     * I2S channel configuration.
     */

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(
            I2S_NUM_0,
            I2S_ROLE_MASTER
        );

    esp_err_t err = i2s_new_channel(
        &chan_cfg,
        tx,
        NULL
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "I2S channel error: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    i2s_std_config_t std_cfg = {

        .clk_cfg =
            I2S_STD_CLK_DEFAULT_CONFIG(
                SAMPLE_RATE
            ),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_16BIT,
                I2S_SLOT_MODE_STEREO
            ),

        .gpio_cfg = {

            .mclk = I2S_GPIO_UNUSED,
            .bclk = SPEAKER_BCLK,
            .ws = SPEAKER_WS,
            .dout = SPEAKER_DOUT,
            .din = I2S_GPIO_UNUSED
        }
    };

    err = i2s_channel_init_std_mode(
        *tx,
        &std_cfg
    );

    if (err != ESP_OK) {

        i2s_del_channel(*tx);
        *tx = NULL;

        return err;
    }

    err = i2s_channel_enable(*tx);

    if (err != ESP_OK) {

        i2s_del_channel(*tx);
        *tx = NULL;

        return err;
    }

    ESP_LOGI(TAG, "Speaker I2S enabled");

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Close speaker
 * --------------------------------------------------------- */

static void speaker_close(
    i2s_chan_handle_t tx)
{
    if (tx != NULL) {

        i2s_channel_disable(tx);
        i2s_del_channel(tx);
    }
}

/* ---------------------------------------------------------
 * Write audio
 * --------------------------------------------------------- */

static esp_err_t speaker_write_frames(
    i2s_chan_handle_t tx,
    const int16_t *audio,
    size_t frames)
{
    size_t total_bytes =
        frames * 2 * sizeof(int16_t);

    size_t position = 0;

    while (position < total_bytes) {

        size_t bytes_written = 0;

        esp_err_t err = i2s_channel_write(
            tx,
            (const uint8_t *)audio + position,
            total_bytes - position,
            &bytes_written,
            AUDIO_TIMEOUT_MS
        );

        if (err != ESP_OK) {
            return err;
        }

        if (bytes_written == 0) {
            return ESP_ERR_TIMEOUT;
        }

        position += bytes_written;
    }

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Send silence before and after audio
 * --------------------------------------------------------- */

static esp_err_t speaker_write_silence(
    i2s_chan_handle_t tx,
    unsigned int duration_ms)
{
    int16_t silence[BLOCK_FRAMES * 2] = {0};

    size_t remaining =
        SAMPLE_RATE * duration_ms / 1000;

    while (remaining > 0) {

        size_t frames = remaining;

        if (frames > BLOCK_FRAMES) {

            frames = BLOCK_FRAMES;
        }

        esp_err_t err = speaker_write_frames(
            tx,
            silence,
            frames
        );

        if (err != ESP_OK) {
            return err;
        }

        remaining -= frames;
    }

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Recorded voice playback
 * --------------------------------------------------------- */

static esp_err_t speaker_play_audio(
    const int16_t *samples,
    size_t sample_count,
    const char *voice_name)
{
    if (samples == NULL || sample_count == 0) {

        return ESP_ERR_INVALID_ARG;
    }

    SemaphoreHandle_t mutex =
        speaker_get_mutex();

    if (mutex == NULL) {

        return ESP_ERR_NO_MEM;
    }

    if (xSemaphoreTake(
            mutex,
            portMAX_DELAY
        ) != pdTRUE) {

        return ESP_FAIL;
    }

    i2s_chan_handle_t tx = NULL;

    esp_err_t err = speaker_open(&tx);

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Speaker open failed: %s",
            esp_err_to_name(err)
        );

        xSemaphoreGive(mutex);

        return err;
    }

    ESP_LOGI(
        TAG,
        "Playing voice: %s",
        voice_name
    );

    ESP_LOGI(
        TAG,
        "Samples: %lu, duration: %.2f seconds",
        (unsigned long)sample_count,
        (double)sample_count / SAMPLE_RATE
    );

    /* Allow clocks and amplifier to settle */

    err = speaker_write_silence(tx, 150);

    int16_t stereo[BLOCK_FRAMES * 2];

    size_t position = 0;

    int32_t peak = 0;

    while (err == ESP_OK &&
           position < sample_count) {

        size_t frames =
            sample_count - position;

        if (frames > BLOCK_FRAMES) {

            frames = BLOCK_FRAMES;
        }

        for (size_t i = 0; i < frames; i++) {

            int16_t sample =
                samples[position + i];

            int32_t magnitude = sample;

            if (magnitude < 0) {

                magnitude = -magnitude;
            }

            if (magnitude > peak) {

                peak = magnitude;
            }

            stereo[i * 2] = sample;

            stereo[i * 2 + 1] = sample;
        }

        err = speaker_write_frames(
            tx,
            stereo,
            frames
        );

        if (err != ESP_OK) {

            ESP_LOGE(
                TAG,
                "Playback error: %s",
                esp_err_to_name(err)
            );

            break;
        }

        position += frames;
    }

    ESP_LOGI(
        TAG,
        "Audio peak amplitude: %ld",
        (long)peak
    );

    /*
     * Push the remaining recorded samples
     * through the DMA buffers.
     */

    if (err == ESP_OK) {

        err = speaker_write_silence(tx, 400);
    }

    speaker_close(tx);

    xSemaphoreGive(mutex);

    if (err == ESP_OK) {

        ESP_LOGI(
            TAG,
            "Voice playback completed: %s",
            voice_name
        );

    } else {

        ESP_LOGE(
            TAG,
            "Speaker failed: %s",
            esp_err_to_name(err)
        );
    }

    return err;
}

/* ---------------------------------------------------------
 * Recorded responses
 * --------------------------------------------------------- */

esp_err_t speaker_play_started(void)
{
    return speaker_play_audio(
        started_audio,
        started_audio_samples,
        "Started"
    );
}

esp_err_t speaker_play_qmi(void)
{
    return speaker_play_audio(
        opened_qmi_audio,
        opened_qmi_audio_samples,
        "Opened QMI"
    );
}

esp_err_t speaker_play_max(void)
{
    return speaker_play_audio(
        opened_max_audio,
        opened_max_audio_samples,
        "Opened MAX"
    );
}

esp_err_t speaker_play_bmp(void)
{
    return speaker_play_audio(
        opened_bmp_audio,
        opened_bmp_audio_samples,
        "Opened BMP"
    );
}

/* ---------------------------------------------------------
 * Original hardware beep test
 * --------------------------------------------------------- */

esp_err_t speaker_test_play(void)
{
    SemaphoreHandle_t mutex =
        speaker_get_mutex();

    if (mutex == NULL) {

        return ESP_ERR_NO_MEM;
    }

    if (xSemaphoreTake(
            mutex,
            portMAX_DELAY
        ) != pdTRUE) {

        return ESP_FAIL;
    }

    i2s_chan_handle_t tx = NULL;

    esp_err_t err = speaker_open(&tx);

    if (err != ESP_OK) {

        xSemaphoreGive(mutex);

        return err;
    }

    ESP_LOGI(TAG, "Playing test tone");

    err = speaker_write_silence(tx, 150);

    int16_t audio[BLOCK_FRAMES * 2];

    const int total_frames =
        SAMPLE_RATE * TONE_MS / 1000;

    int sent_frames = 0;

    while (err == ESP_OK &&
           sent_frames < total_frames) {

        int frames =
            total_frames - sent_frames;

        if (frames > BLOCK_FRAMES) {

            frames = BLOCK_FRAMES;
        }

        for (int i = 0; i < frames; i++) {

            int frame_index =
                sent_frames + i;

            float phase =
                2.0f * 3.14159265f *
                TONE_HZ * frame_index /
                SAMPLE_RATE;

            int16_t sample =
                (int16_t)(
                    5000.0f * sinf(phase)
                );

            audio[i * 2] = sample;

            audio[i * 2 + 1] = sample;
        }

        err = speaker_write_frames(
            tx,
            audio,
            (size_t)frames
        );

        if (err != ESP_OK) {

            break;
        }

        sent_frames += frames;
    }

    if (err == ESP_OK) {

        err = speaker_write_silence(tx, 400);
    }

    speaker_close(tx);

    xSemaphoreGive(mutex);

    if (err == ESP_OK) {

        ESP_LOGI(TAG, "Test tone finished");
    }

    return err;
}