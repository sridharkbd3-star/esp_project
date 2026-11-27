
#include "voice_recognition.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2s_std.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "model_path.h"

#define TAG "VOICE_RECOGNITION"

#define MIC_PORT          I2S_NUM_1

#define MIC_WS            GPIO_NUM_2
#define MIC_BCLK          GPIO_NUM_15
#define MIC_DIN           GPIO_NUM_39

#define MIC_CHANNEL       1
#define MIC_GAIN          4

#define SAMPLE_RATE       16000

#define MODEL_TIMEOUT     6000

#define VOICE_TASK_STACK  8192
#define VOICE_TASK_PRIO   3
#define VOICE_TASK_CORE   1

#define COMMAND_COOLDOWN_MS  800

#define STAT_INTERVAL_US     5000000LL

/* =========================================================
 * Global variables
 * ========================================================= */

static TaskHandle_t s_task = NULL;

static i2s_chan_handle_t s_rx = NULL;

static atomic_bool s_paused = false;

static atomic_uint s_generation = 0;

static srmodel_list_t *s_models = NULL;

static const esp_mn_iface_t *s_multinet = NULL;

static model_iface_data_t *s_model_data = NULL;

static int32_t *s_raw_buffer = NULL;

static int16_t *s_mn_buffer = NULL;

static int s_mn_chunk = 0;

static int32_t s_dc = 0;

static bool s_commands_allocated = false;

static voice_command_callback_t s_callback = NULL;

static void *s_user_data = NULL;

/* =========================================================
 * Pause and resume
 * ========================================================= */

void voice_recognition_pause(void)
{
    atomic_store(&s_paused, true);

    atomic_fetch_add(&s_generation, 1);
}

void voice_recognition_resume(void)
{
    atomic_fetch_add(&s_generation, 1);

    atomic_store(&s_paused, false);
}

bool voice_recognition_is_paused(void)
{
    return atomic_load(&s_paused);
}

static bool recognition_cancelled(
    unsigned int generation
)
{
    return atomic_load(&s_paused) ||
           atomic_load(&s_generation) != generation;
}

/* =========================================================
 * Command names
 * ========================================================= */

static const char *command_name(int id)
{
    switch (id) {

        case VOICE_COMMAND_START:
            return "START";

        case VOICE_COMMAND_QMI:
            return "OPEN QMI";

        case VOICE_COMMAND_MAX:
            return "OPEN MAX";

        case VOICE_COMMAND_BMP:
            return "OPEN BMP";

        case VOICE_COMMAND_BACK:
            return "GO BACK";

        default:
            return "UNKNOWN";
    }
}

/* =========================================================
 * Microphone cleanup
 * ========================================================= */

static void microphone_close(void)
{
    if (s_rx != NULL) {

        i2s_channel_disable(s_rx);

        i2s_del_channel(s_rx);

        s_rx = NULL;
    }
}

/* =========================================================
 * Initialize microphone
 * ========================================================= */

static esp_err_t microphone_init(void)
{
    esp_err_t err;

    i2s_chan_config_t channel_config =
        I2S_CHANNEL_DEFAULT_CONFIG(
            MIC_PORT,
            I2S_ROLE_MASTER
        );

    /*
     * Increased DMA buffering helps tolerate
     * temporary MultiNet processing delays.
     */

    channel_config.dma_desc_num = 12;

    channel_config.dma_frame_num = 256;

    err = i2s_new_channel(
        &channel_config,
        NULL,
        &s_rx
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "I2S channel creation failed: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    i2s_std_config_t std_config = {

        .clk_cfg =
            I2S_STD_CLK_DEFAULT_CONFIG(
                SAMPLE_RATE
            ),

        .slot_cfg =
            I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT,
                I2S_SLOT_MODE_STEREO
            ),

        .gpio_cfg = {

            .mclk = I2S_GPIO_UNUSED,

            .bclk = MIC_BCLK,

            .ws = MIC_WS,

            .dout = I2S_GPIO_UNUSED,

            .din = MIC_DIN,

            .invert_flags = {

                .mclk_inv = false,

                .bclk_inv = false,

                .ws_inv = false
            }
        }
    };

    std_config.slot_cfg.slot_mask =
        I2S_STD_SLOT_BOTH;

    err = i2s_channel_init_std_mode(
        s_rx,
        &std_config
    );

    if (err != ESP_OK) {

        microphone_close();

        return err;
    }

    err = i2s_channel_enable(s_rx);

    if (err != ESP_OK) {

        microphone_close();

        return err;
    }

    s_dc = 0;

    ESP_LOGI(
        TAG,
        "Microphone initialized: %d Hz",
        SAMPLE_RATE
    );

    return ESP_OK;
}

/* =========================================================
 * Register speech commands
 * ========================================================= */

static esp_err_t register_commands(void)
{
    esp_err_t err;

    err = esp_mn_commands_alloc(
        s_multinet,
        s_model_data
    );

    if (err != ESP_OK) {
        return err;
    }

    s_commands_allocated = true;

    esp_mn_commands_clear();

    err = esp_mn_commands_add(
        VOICE_COMMAND_START,
        "start"
    );

    if (err != ESP_OK) {
        return err;
    }

    err = esp_mn_commands_add(
        VOICE_COMMAND_QMI,
        "open cue em eye"
    );

    if (err != ESP_OK) {
        return err;
    }

    err = esp_mn_commands_add(
        VOICE_COMMAND_QMI,
        "open motion"
    );

    if (err != ESP_OK) {
        return err;
    }

    err = esp_mn_commands_add(
        VOICE_COMMAND_MAX,
        "open max"
    );

    if (err != ESP_OK) {
        return err;
    }

    err = esp_mn_commands_add(
        VOICE_COMMAND_BMP,
        "open bee em pee"
    );

    if (err != ESP_OK) {
        return err;
    }

    err = esp_mn_commands_add(
        VOICE_COMMAND_BACK,
        "go back"
    );

    if (err != ESP_OK) {
        return err;
    }

    esp_mn_error_t *errors =
        esp_mn_commands_update();

    if (errors != NULL) {

        ESP_LOGE(
            TAG,
            "Speech command update failed"
        );

        return ESP_FAIL;
    }

    ESP_LOGI(
        TAG,
        "Six phrases registered successfully"
    );

    esp_mn_commands_print();

    return ESP_OK;
}

/* =========================================================
 * Initialize MultiNet7
 * ========================================================= */

static esp_err_t multinet_init(void)
{
    s_models = esp_srmodel_init("model");

    if (s_models == NULL) {

        ESP_LOGE(
            TAG,
            "Model partition loading failed"
        );

        return ESP_FAIL;
    }

    char *model_name = esp_srmodel_filter(
        s_models,
        "mn7",
        ESP_MN_ENGLISH
    );

    if (model_name == NULL) {

        ESP_LOGE(
            TAG,
            "MultiNet7 English model not found"
        );

        return ESP_FAIL;
    }

    ESP_LOGI(
        TAG,
        "Selected model: %s",
        model_name
    );

    s_multinet =
        esp_mn_handle_from_name(model_name);

    if (s_multinet == NULL) {

        ESP_LOGE(
            TAG,
            "MultiNet interface unavailable"
        );

        return ESP_FAIL;
    }

    s_model_data = s_multinet->create(
        model_name,
        MODEL_TIMEOUT
    );

    if (s_model_data == NULL) {

        ESP_LOGE(
            TAG,
            "MultiNet creation failed"
        );

        return ESP_FAIL;
    }

    s_mn_chunk =
        s_multinet->get_samp_chunksize(
            s_model_data
        );

    if (s_mn_chunk <= 0) {

        ESP_LOGE(
            TAG,
            "Invalid MultiNet chunk size"
        );

        return ESP_FAIL;
    }

    ESP_LOGI(
        TAG,
        "MultiNet chunk size: %d",
        s_mn_chunk
    );

    esp_err_t err = register_commands();

    if (err != ESP_OK) {
        return err;
    }

    /* Stereo 32-bit microphone input buffer */

    s_raw_buffer = heap_caps_malloc(
        s_mn_chunk *
        2 *
        sizeof(int32_t),

        MALLOC_CAP_INTERNAL |
        MALLOC_CAP_8BIT
    );

    if (s_raw_buffer == NULL) {

        ESP_LOGE(
            TAG,
            "Microphone buffer allocation failed"
        );

        return ESP_ERR_NO_MEM;
    }

    /* Mono 16-bit MultiNet input buffer */

    s_mn_buffer = heap_caps_malloc(
        s_mn_chunk * sizeof(int16_t),

        MALLOC_CAP_INTERNAL |
        MALLOC_CAP_8BIT
    );

    if (s_mn_buffer == NULL) {

        ESP_LOGE(
            TAG,
            "MultiNet buffer allocation failed"
        );

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

/* =========================================================
 * Read one continuous microphone frame
 * ========================================================= */

static esp_err_t microphone_read_frame(
    unsigned int generation,
    uint32_t *average,
    uint32_t *peak,
    uint32_t *clipped
)
{
    size_t required_bytes =
        s_mn_chunk *
        2 *
        sizeof(int32_t);

    size_t total_bytes = 0;

    uint8_t *destination =
        (uint8_t *)s_raw_buffer;

    while (total_bytes < required_bytes) {

        if (recognition_cancelled(generation)) {

            return ESP_ERR_INVALID_STATE;
        }

        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            s_rx,

            destination + total_bytes,

            required_bytes - total_bytes,

            &bytes_read,

            1000
        );

        if (err != ESP_OK) {
            return err;
        }

        if (bytes_read == 0) {
            return ESP_ERR_TIMEOUT;
        }

        total_bytes += bytes_read;
    }

    uint64_t amplitude_sum = 0;

    uint32_t local_peak = 0;

    uint32_t local_clipped = 0;

    for (int i = 0;
         i < s_mn_chunk;
         i++) {

        /*
         * Extract the verified right
         * microphone channel.
         */

        int32_t sample =
            s_raw_buffer[
                i * 2 + MIC_CHANNEL
            ] >> 16;

        /* Remove DC offset */

        s_dc += (sample - s_dc) / 256;

        sample -= s_dc;

        /* Preserve the working gain */

        sample *= MIC_GAIN;

        /* Prevent clipping overflow */

        if (sample > 32767) {

            sample = 32767;

            local_clipped++;

        } else if (sample < -32768) {

            sample = -32768;

            local_clipped++;
        }

        s_mn_buffer[i] = (int16_t)sample;

        uint32_t amplitude =
            sample < 0 ?
            (uint32_t)(-sample) :
            (uint32_t)sample;

        amplitude_sum += amplitude;

        if (amplitude > local_peak) {

            local_peak = amplitude;
        }
    }

    *average =
        (uint32_t)(
            amplitude_sum / s_mn_chunk
        );

    *peak = local_peak;

    *clipped = local_clipped;

    return ESP_OK;
}

/* =========================================================
 * Execute recognized command
 * ========================================================= */

static void execute_command(
    int id,
    float confidence,
    unsigned int generation
)
{
    if (recognition_cancelled(generation)) {
        return;
    }

    if (id < VOICE_COMMAND_START ||
        id > VOICE_COMMAND_BACK) {

        ESP_LOGW(
            TAG,
            "Invalid command ID: %d",
            id
        );

        return;
    }

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "COMMAND DETECTED"
    );

    ESP_LOGI(
        TAG,
        "Command ID: %d",
        id
    );

    ESP_LOGI(
        TAG,
        "Command name: %s",
        command_name(id)
    );

    ESP_LOGI(
        TAG,
        "Confidence: %.3f",
        confidence
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    if (s_callback != NULL &&
        !recognition_cancelled(generation)) {

        ESP_LOGI(
            TAG,
            "Executing voice command: %s",
            command_name(id)
        );

        s_callback(
            (voice_command_t)id,
            s_user_data
        );
    }
}

/* =========================================================
 * Cleanup
 * ========================================================= */

static void voice_cleanup(void)
{
    microphone_close();

    if (s_raw_buffer != NULL) {

        heap_caps_free(s_raw_buffer);

        s_raw_buffer = NULL;
    }

    if (s_mn_buffer != NULL) {

        heap_caps_free(s_mn_buffer);

        s_mn_buffer = NULL;
    }

    if (s_commands_allocated) {

        esp_mn_commands_free();

        s_commands_allocated = false;
    }

    if (s_multinet != NULL &&
        s_model_data != NULL) {

        s_multinet->destroy(
            s_model_data
        );

        s_model_data = NULL;
    }

    if (s_models != NULL) {

        esp_srmodel_deinit(s_models);

        s_models = NULL;
    }

    s_multinet = NULL;
}

/* =========================================================
 * Continuous voice recognition task
 * ========================================================= */

static void voice_recognition_task(
    void *arg
)
{
    (void)arg;

    esp_err_t err = multinet_init();

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "MultiNet initialization failed: %s",
            esp_err_to_name(err)
        );

        goto task_exit;
    }

    err = microphone_init();

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Microphone initialization failed: %s",
            esp_err_to_name(err)
        );

        goto task_exit;
    }

    s_multinet->clean(s_model_data);

    unsigned int generation =
        atomic_load(&s_generation);

    int64_t last_command_time = 0;

    int64_t last_stat_time =
        esp_timer_get_time();

    uint32_t frame_count = 0;

    uint64_t processing_total = 0;

    uint64_t processing_max = 0;

    uint32_t clipping_total = 0;

    uint32_t interval_peak = 0;

    uint64_t amplitude_total = 0;

    bool pause_logged = false;

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "CONTINUOUS VOICE RECOGNITION READY"
    );

    ESP_LOGI(
        TAG,
        "Microphone gain: %d",
        MIC_GAIN
    );

    ESP_LOGI(
        TAG,
        "Always listening mode enabled"
    );

    ESP_LOGI(
        TAG,
        "Voice navigation enabled"
    );

    ESP_LOGI(
        TAG,
        "No wake word required"
    );

    ESP_LOGI(
        TAG,
        "Available commands:"
    );

    ESP_LOGI(TAG, "1. Start");
    ESP_LOGI(TAG, "2. Open QMI / Open Motion");
    ESP_LOGI(TAG, "3. Open MAX");
    ESP_LOGI(TAG, "4. Open BMP");
    ESP_LOGI(TAG, "5. Go back");

    ESP_LOGI(
        TAG,
        "================================"
    );

    while (true) {

        /*
         * Pause during speaker playback.
         * Close microphone to discard
         * buffered speaker audio.
         */

        if (voice_recognition_is_paused()) {

            if (!pause_logged) {

                ESP_LOGI(
                    TAG,
                    "Listening paused"
                );

                microphone_close();

                s_multinet->clean(
                    s_model_data
                );

                pause_logged = true;
            }

            vTaskDelay(
                pdMS_TO_TICKS(20)
            );

            continue;
        }

        /*
         * Restart microphone automatically
         * after speaker playback.
         */

        if (pause_logged ||
            s_rx == NULL ||
            atomic_load(&s_generation) !=
            generation) {

            microphone_close();

            s_multinet->clean(
                s_model_data
            );

            err = microphone_init();

            if (err != ESP_OK) {

                ESP_LOGE(
                    TAG,
                    "Microphone restart failed: %s",
                    esp_err_to_name(err)
                );

                vTaskDelay(
                    pdMS_TO_TICKS(500)
                );

                continue;
            }

            generation =
                atomic_load(&s_generation);

            pause_logged = false;

            last_stat_time =
                esp_timer_get_time();

            frame_count = 0;

            processing_total = 0;

            processing_max = 0;

            clipping_total = 0;

            interval_peak = 0;

            amplitude_total = 0;

            ESP_LOGI(
                TAG,
                "Continuous listening resumed"
            );
        }

        uint32_t average = 0;

        uint32_t peak = 0;

        uint32_t clipped = 0;

        /*
         * Read one frame.
         * For 512 samples at 16 kHz,
         * each frame contains 32 ms of audio.
         */

        err = microphone_read_frame(
            generation,
            &average,
            &peak,
            &clipped
        );

        if (err != ESP_OK) {

            if (err != ESP_ERR_INVALID_STATE) {

                ESP_LOGW(
                    TAG,
                    "Microphone read failed: %s",
                    esp_err_to_name(err)
                );

                microphone_close();

                s_multinet->clean(
                    s_model_data
                );

                vTaskDelay(
                    pdMS_TO_TICKS(50)
                );
            }

            continue;
        }

        if (recognition_cancelled(generation)) {

            continue;
        }

        /*
         * Feed audio directly to MultiNet7.
         * No fixed recording duration.
         */

        int64_t processing_start =
            esp_timer_get_time();

        esp_mn_state_t state =
            s_multinet->detect(
                s_model_data,
                s_mn_buffer
            );

        uint64_t processing_time =
            esp_timer_get_time() -
            processing_start;

        frame_count++;

        processing_total += processing_time;

        amplitude_total += average;

        clipping_total += clipped;

        if (processing_time > processing_max) {

            processing_max =
                processing_time;
        }

        if (peak > interval_peak) {

            interval_peak = peak;
        }

        if (recognition_cancelled(generation)) {

            continue;
        }

        /* Command detected */

        if (state == ESP_MN_STATE_DETECTED) {

            esp_mn_results_t *results =
                s_multinet->get_results(
                    s_model_data
                );

            if (results != NULL &&
                results->num > 0) {

                int id =
                    results->command_id[0];

                float confidence =
                    results->prob[0];

                int64_t now =
                    esp_timer_get_time();

                bool cooldown_finished =
                    last_command_time == 0 ||
                    now - last_command_time >=
                    COMMAND_COOLDOWN_MS * 1000LL;

                if (cooldown_finished &&
                    id >= VOICE_COMMAND_START &&
                    id <= VOICE_COMMAND_BACK) {

                    last_command_time = now;

                    execute_command(
                        id,
                        confidence,
                        generation
                    );
                }
            }

            s_multinet->clean(
                s_model_data
            );
        }

        /*
         * Automatically reset recognition
         * when the model reaches its timeout.
         */

        else if (state == ESP_MN_STATE_TIMEOUT) {

            s_multinet->clean(
                s_model_data
            );
        }

        /* Periodic performance diagnostics */

        int64_t now =
            esp_timer_get_time();

        int64_t elapsed =
            now - last_stat_time;

        if (elapsed >= STAT_INTERVAL_US &&
            frame_count > 0) {

            double sample_rate =
                ((double)frame_count *
                 s_mn_chunk *
                 1000000.0) /
                elapsed;

            double average_processing_ms =
                ((double)processing_total /
                 frame_count) /
                1000.0;

            double frame_duration_ms =
                ((double)s_mn_chunk /
                 SAMPLE_RATE) *
                1000.0;

            ESP_LOGI(
                TAG,
                "Listening | Rate: %.0f Hz | "
                "Average: %lu | Peak: %lu | "
                "Clipped: %lu",
                sample_rate,

                (unsigned long)(
                    amplitude_total /
                    frame_count
                ),

                (unsigned long)interval_peak,

                (unsigned long)clipping_total
            );

            ESP_LOGI(
                TAG,
                "MultiNet processing: "
                "avg %.2f ms, max %.2f ms, "
                "frame %.2f ms",

                average_processing_ms,

                (double)processing_max /
                1000.0,

                frame_duration_ms
            );

            if (sample_rate < 15000.0 ||
                average_processing_ms >=
                frame_duration_ms) {

                ESP_LOGW(
                    TAG,
                    "Recognition processing "
                    "may be falling behind "
                    "real-time audio"
                );
            }

            last_stat_time = now;

            frame_count = 0;

            processing_total = 0;

            processing_max = 0;

            clipping_total = 0;

            interval_peak = 0;

            amplitude_total = 0;
        }

        /*
         * Give FreeRTOS idle task CPU time.
         * Helps prevent watchdog starvation.
         */

        vTaskDelay(1);
    }

task_exit:

    voice_cleanup();

    s_task = NULL;

    vTaskDelete(NULL);
}

/* =========================================================
 * Public start function
 * ========================================================= */

esp_err_t voice_recognition_start(
    voice_command_callback_t callback,
    void *user_data
)
{
    if (s_task != NULL) {

        return ESP_ERR_INVALID_STATE;
    }

    if (callback == NULL) {

        return ESP_ERR_INVALID_ARG;
    }

    s_callback = callback;

    s_user_data = user_data;

    atomic_store(&s_paused, false);

    atomic_store(&s_generation, 0);

    BaseType_t result =
        xTaskCreatePinnedToCore(
            voice_recognition_task,

            "voice_recognition",

            VOICE_TASK_STACK,

            NULL,

            VOICE_TASK_PRIO,

            &s_task,

            VOICE_TASK_CORE
        );

    if (result != pdPASS) {

        s_task = NULL;

        ESP_LOGE(
            TAG,
            "Voice recognition task creation failed"
        );

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
