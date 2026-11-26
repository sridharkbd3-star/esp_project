
#ifndef SPEAKER_TEST_H
#define SPEAKER_TEST_H

#include "esp_err.h"

/* Original hardware beep test */
esp_err_t speaker_test_play(void);

/* Recorded voice responses */
esp_err_t speaker_play_started(void);
esp_err_t speaker_play_qmi(void);
esp_err_t speaker_play_max(void);
esp_err_t speaker_play_bmp(void);

#endif
