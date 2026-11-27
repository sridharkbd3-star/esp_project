#ifndef APP_STATE_H
#define APP_STATE_H

typedef enum {
    APP_STATE_HOME = 0,
    APP_STATE_SENSOR_MENU,
    APP_STATE_QMI,
    APP_STATE_BMP,
    APP_STATE_MAX,
    APP_STATE_BLUETOOTH
} app_state_t;

#endif