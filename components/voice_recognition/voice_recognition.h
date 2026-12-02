#ifndef VOICE_RECOGNITION_H
#define VOICE_RECOGNITION_H

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {

    VOICE_COMMAND_START     = 1,
    VOICE_COMMAND_QMI       = 2,
    VOICE_COMMAND_MAX       = 3,
    VOICE_COMMAND_BMP       = 4,
    VOICE_COMMAND_BACK      = 5,
    VOICE_COMMAND_BLUETOOTH = 6,
    VOICE_COMMAND_WIFI      = 7

} voice_command_t;

typedef void (*voice_command_callback_t)(
    voice_command_t command,
    void *user_data
);

esp_err_t voice_recognition_start(
    voice_command_callback_t callback,
    void *user_data
);

void voice_recognition_pause(void);

void voice_recognition_resume(void);

bool voice_recognition_is_paused(void);

/* OTA startup diagnostics */

bool voice_recognition_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif