#ifndef UI_H
#define UI_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UI_EVENT_START = 0,
    UI_EVENT_QMI,
    UI_EVENT_BMP,
    UI_EVENT_MAX,
    UI_EVENT_BACK,
    UI_EVENT_BLUETOOTH
} ui_event_t;

typedef void (*ui_event_callback_t)(
    ui_event_t event,
    void *user_data
);

esp_err_t ui_init(void);

void ui_register_event_callback(
    ui_event_callback_t callback,
    void *user_data
);

/* Screen navigation */

void ui_show_home(void);
void ui_show_menu(void);
void ui_show_qmi(void);
void ui_show_bmp(void);
void ui_show_max(void);
void ui_show_bluetooth(void);

/* QMI8658 structured update */

void ui_set_qmi_values(
    bool available,
    float ax,
    float ay,
    float az,
    float gx,
    float gy,
    float gz
);

/* BMP280 structured update */

void ui_set_bmp_values(
    bool available,
    float temperature_c,
    float pressure_hpa
);

/* MAX30100 structured update */

void ui_set_max_values(
    bool available,
    uint32_t red,
    uint32_t ir
);

/* Legacy sensor interfaces */

void ui_set_qmi_text(const char *text);
void ui_set_bmp_text(const char *text);
void ui_set_max_text(const char *text);

/* Backward compatibility */

void ui_set_sensor_text(const char *text);

#ifdef __cplusplus
}
#endif

#endif