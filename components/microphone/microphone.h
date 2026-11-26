
#ifndef MICROPHONE_H
#define MICROPHONE_H

#include "esp_err.h"

/* Starts a background microphone level-monitoring task */
esp_err_t microphone_start_test(void);

#endif
