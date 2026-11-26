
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

/* =========================================================
 * Configuration
 * ========================================================= */

#define TAG "VOICE_RECOGNITION"

#define MIC_PORT          I2S_NUM_1
#define MIC_WS            GPIO_NUM_2
#define MIC_BCLK          GPIO_NUM_15
#define MIC_DIN           GPIO_NUM_39

#define MIC_CHANNEL       1
#define MIC_GAIN          4

#define SAMPLE_RATE       16000
#define RECORD_SECONDS    3
#define RECORD_SAMPLES    (SAMPLE_RATE * RECORD_SECONDS)

#define READ_SAMPLES      256
#define MODEL_TIMEOUT     6000
#define PADDING_MS        1000

#define TEST_DELAY_MS     1000

#define VOICE_TASK_STACK  8192
#define VOICE_TASK_PRIO   3
#define VOICE_TASK_CORE   1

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

static int16_t *s_recording = NULL;
static int16_t *s_mn_buffer = NULL;

static int s_mn_chunk = 0;

static int32_t s_raw[READ_SAMPLES * 2];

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

static bool test_cancelled(unsigned int generation)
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
 * Microphone close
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
 * Microphone initialization
 * ========================================================= */

static esp_err_t microphone_init(void)
{
    esp_err_t err;

    i2s_chan_config_t channel_config =
        I2S_CHANNEL_DEFAULT_CONFIG(
            MIC_PORT,
            I2S_ROLE_MASTER
        );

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
        "Five commands registered"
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
        ESP_MN_PREFIX,
        ESP_MN_ENGLISH
    );

    if (model_name == NULL) {

        ESP_LOGE(
            TAG,
            "English MultiNet model not found"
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
 * Record microphone audio
 * ========================================================= */

static esp_err_t record_audio(
    unsigned int generation
)
{
    size_t total_samples = 0;

    int32_t dc = 0;

    uint64_t amplitude_sum = 0;

    int32_t peak = 0;

    uint32_t clipped = 0;

    int64_t start_time =
        esp_timer_get_time();

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "LISTENING - SAY ONE COMMAND"
    );

    ESP_LOGI(
        TAG,
        "================================"
    );

    while (total_samples < RECORD_SAMPLES) {

        if (test_cancelled(generation)) {
            return ESP_ERR_INVALID_STATE;
        }

        size_t bytes_read = 0;

        esp_err_t err = i2s_channel_read(
            s_rx,
            s_raw,
            sizeof(s_raw),
            &bytes_read,
            1000
        );

        if (err != ESP_OK) {
            return err;
        }

        size_t frames =
            bytes_read /
            (2 * sizeof(int32_t));

        for (size_t i = 0;
             i < frames;
             i++) {

            if (total_samples >=
                RECORD_SAMPLES) {
                break;
            }

            int32_t sample =
                s_raw[
                    i * 2 + MIC_CHANNEL
                ] >> 16;

            /* Remove DC offset */

            dc += (sample - dc) / 256;

            sample -= dc;

            /* Apply microphone gain */

            sample *= MIC_GAIN;

            /* Prevent integer overflow */

            if (sample > 32767) {

                sample = 32767;

                clipped++;

            } else if (sample < -32768) {

                sample = -32768;

                clipped++;
            }

            s_recording[total_samples++] =
                (int16_t)sample;

            int32_t amplitude =
                sample < 0 ? -sample : sample;

            amplitude_sum += amplitude;

            if (amplitude > peak) {
                peak = amplitude;
            }
        }
    }

    int64_t elapsed =
        esp_timer_get_time() - start_time;

    ESP_LOGI(
        TAG,
        "Recording completed"
    );

    ESP_LOGI(
        TAG,
        "Samples: %u",
        (unsigned int)total_samples
    );

    ESP_LOGI(
        TAG,
        "Recording time: %.2f seconds",
        (double)elapsed / 1000000.0
    );

    ESP_LOGI(
        TAG,
        "Average amplitude: %u",
        (unsigned int)(
            amplitude_sum / total_samples
        )
    );

    ESP_LOGI(
        TAG,
        "Peak amplitude: %ld",
        (long)peak
    );

    ESP_LOGI(
        TAG,
        "Clipped samples: %lu",
        (unsigned long)clipped
    );

    return ESP_OK;
}

/* =========================================================
 * Recognize and execute voice command
 * ========================================================= */

static void recognize_audio(
    unsigned int generation
)
{
    if (test_cancelled(generation)) {
        return;
    }

    s_multinet->clean(s_model_data);

    const size_t padding_samples =
        (SAMPLE_RATE * PADDING_MS) / 1000;

    const size_t total_samples =
        RECORD_SAMPLES + padding_samples;

    bool detected = false;

    int detected_id = 0;

    int64_t start_time =
        esp_timer_get_time();

    ESP_LOGI(
        TAG,
        "Processing voice command"
    );

    for (size_t offset = 0;
         offset < total_samples;
         offset += s_mn_chunk) {

        if (test_cancelled(generation)) {
            break;
        }

        memset(
            s_mn_buffer,
            0,
            s_mn_chunk * sizeof(int16_t)
        );

        for (int i = 0;
             i < s_mn_chunk;
             i++) {

            size_t index = offset + i;

            if (index < RECORD_SAMPLES) {

                s_mn_buffer[i] =
                    s_recording[index];
            }
        }

        esp_mn_state_t state =
            s_multinet->detect(
                s_model_data,
                s_mn_buffer
            );

        if (state ==
            ESP_MN_STATE_DETECTED) {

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

                if (id >= VOICE_COMMAND_START &&
                    id <= VOICE_COMMAND_BACK) {

                    detected = true;

                    detected_id = id;

                    break;
                }
            }
        }

        if (state == ESP_MN_STATE_TIMEOUT) {
            break;
        }

        /* Allow FreeRTOS idle task to run */

        vTaskDelay(1);
    }

    int64_t elapsed =
        esp_timer_get_time() - start_time;

    ESP_LOGI(
        TAG,
        "Processing time: %.2f seconds",
        (double)elapsed / 1000000.0
    );

    s_multinet->clean(s_model_data);

    if (test_cancelled(generation)) {

        ESP_LOGI(
            TAG,
            "Recognition cancelled"
        );

        return;
    }

    if (!detected) {

        ESP_LOGW(
            TAG,
            "NO COMMAND RECOGNIZED"
        );

        return;
    }

    /* =====================================================
     * Execute the recognized command.
     * This enables screen navigation and speaker responses.
     * ===================================================== */

    if (s_callback != NULL) {

        ESP_LOGI(
            TAG,
            "Executing voice command: %s",
            command_name(detected_id)
        );

        s_callback(
            (voice_command_t)detected_id,
            s_user_data
        );
    }
}

/* =========================================================
 * Release resources
 * ========================================================= */

static void voice_cleanup(void)
{
    microphone_close();

    if (s_recording != NULL) {

        heap_caps_free(s_recording);

        s_recording = NULL;
    }

    if (s_mn_buffer != NULL) {

        heap_caps_free(s_mn_buffer);

        s_mn_buffer = NULL;
    }

    if (s_multinet != NULL &&
        s_model_data != NULL) {

        esp_mn_commands_free();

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
 * Voice recognition task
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

    s_recording = heap_caps_malloc(
        RECORD_SAMPLES * sizeof(int16_t),
        MALLOC_CAP_SPIRAM |
        MALLOC_CAP_8BIT
    );

    if (s_recording == NULL) {

        ESP_LOGE(
            TAG,
            "Recording buffer allocation failed"
        );

        goto task_exit;
    }

    ESP_LOGI(
        TAG,
        "================================"
    );

    ESP_LOGI(
        TAG,
        "VOICE RECOGNITION READY"
    );

    ESP_LOGI(
        TAG,
        "Microphone gain: %d",
        MIC_GAIN
    );

    ESP_LOGI(
        TAG,
        "Recording duration: %d seconds",
        RECORD_SECONDS
    );

    ESP_LOGI(
        TAG,
        "Voice navigation enabled"
    );

    ESP_LOGI(
        TAG,
        "Available commands:"
    );

    ESP_LOGI(TAG, "1. Start");
    ESP_LOGI(TAG, "2. Open QMI");
    ESP_LOGI(TAG, "3. Open MAX");
    ESP_LOGI(TAG, "4. Open BMP");
    ESP_LOGI(TAG, "5. Go back");

    ESP_LOGI(
        TAG,
        "================================"
    );

    while (true) {

        while (voice_recognition_is_paused()) {

            vTaskDelay(
                pdMS_TO_TICKS(50)
            );
        }

        vTaskDelay(
            pdMS_TO_TICKS(TEST_DELAY_MS)
        );

        if (voice_recognition_is_paused()) {
            continue;
        }

        unsigned int generation =
            atomic_load(&s_generation);

        if (test_cancelled(generation)) {
            continue;
        }

        err = microphone_init();

        if (err != ESP_OK) {

            ESP_LOGE(
                TAG,
                "Microphone initialization failed: %s",
                esp_err_to_name(err)
            );

            vTaskDelay(
                pdMS_TO_TICKS(1000)
            );

            continue;
        }

        err = record_audio(generation);

        microphone_close();

        if (err != ESP_OK) {

            ESP_LOGW(
                TAG,
                "Recording cancelled or failed: %s",
                esp_err_to_name(err)
            );

            continue;
        }

        if (!test_cancelled(generation)) {

            recognize_audio(generation);
        }

        vTaskDelay(
            pdMS_TO_TICKS(100)
        );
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
