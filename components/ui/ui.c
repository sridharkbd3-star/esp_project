#include "ui.h"

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "lvgl.h"
#include "esp_log.h"

/* =====================================================
 * NEXUS THEME
 * ===================================================== */

#define UI_SCREEN_SIZE      412

#define UI_BG_COLOR         0x080D16
#define UI_CARD_COLOR       0x172333
#define UI_PRIMARY_COLOR    0x38D9F5
#define UI_TEXT_COLOR       0xF8FAFC
#define UI_MUTED_COLOR      0xB0BED0
#define UI_BORDER_COLOR     0x334155
#define UI_PRESSED_COLOR    0x294057

#define UI_QMI_COLOR        0x38D9F5
#define UI_BMP_COLOR        0xFFBD59
#define UI_MAX_COLOR        0xFF718B
#define UI_MAX_IR_COLOR     0xA78BFA
#define UI_BLE_COLOR        0x659BFF
#define UI_SUCCESS_COLOR    0x40E5A0
#define UI_WIFI_COLOR       0x40E5A0

static const char *TAG = "UI";

/* =====================================================
 * SCREEN OBJECTS
 * ===================================================== */

static lv_obj_t *s_home_screen = NULL;
static lv_obj_t *s_menu_screen = NULL;
static lv_obj_t *s_menu_page_2 = NULL;

static lv_obj_t *s_qmi_screen = NULL;
static lv_obj_t *s_bmp_screen = NULL;
static lv_obj_t *s_max_screen = NULL;
static lv_obj_t *s_bluetooth_screen = NULL;

static lv_obj_t *s_wifi_screen = NULL;
static lv_obj_t *s_wifi_scan_screen = NULL;
static lv_obj_t *s_wifi_password_screen = NULL;

/* OTA widgets are allocated on demand, not at boot. */
static lv_obj_t *s_ota_screen = NULL;
static lv_obj_t *s_ota_network_label = NULL;
static lv_obj_t *s_ota_current_label = NULL;
static lv_obj_t *s_ota_latest_label = NULL;
static lv_obj_t *s_ota_notes_label = NULL;
static lv_obj_t *s_ota_check_button = NULL;
static lv_obj_t *s_ota_progress_label = NULL;
static lv_obj_t *s_ota_progress_track = NULL;
static lv_obj_t *s_ota_progress_fill = NULL;
static lv_obj_t *s_ota_bytes_label = NULL;
static lv_obj_t *s_ota_message_label = NULL;
static lv_obj_t *s_ota_start_button = NULL;
static lv_obj_t *s_ota_back_button = NULL;
static bool s_ota_busy = false;
static bool s_ota_connected = false;
static bool s_ota_available = false;
static bool s_ota_message_override = false;

/* =====================================================
 * QMI8658 OBJECTS
 * ===================================================== */

static lv_obj_t *s_qmi_status_label = NULL;
static lv_obj_t *s_accel_labels[3] = {NULL};
static lv_obj_t *s_gyro_labels[3] = {NULL};

/* =====================================================
 * BMP280 OBJECTS
 * ===================================================== */

static lv_obj_t *s_bmp_status_label = NULL;
static lv_obj_t *s_bmp_temperature_label = NULL;
static lv_obj_t *s_bmp_pressure_label = NULL;
static lv_obj_t *s_bmp_hint_label = NULL;

/* =====================================================
 * MAX30100 OBJECTS
 * ===================================================== */

static lv_obj_t *s_max_status_label = NULL;
static lv_obj_t *s_max_red_label = NULL;
static lv_obj_t *s_max_ir_label = NULL;
static lv_obj_t *s_max_red_hint = NULL;
static lv_obj_t *s_max_ir_hint = NULL;

/* =====================================================
 * BLUETOOTH OBJECTS
 * ===================================================== */

static lv_obj_t *s_ble_status_label = NULL;
static lv_obj_t *s_ble_switch = NULL;
static lv_obj_t *s_ble_data_label = NULL;
static lv_obj_t *s_ble_logo = NULL;

static bool s_ble_updating = false;

/* =====================================================
 * WIFI SETTINGS OBJECTS
 * ===================================================== */

static lv_obj_t *s_wifi_switch = NULL;
static lv_obj_t *s_wifi_status_label = NULL;
static lv_obj_t *s_wifi_ssid_label = NULL;
static lv_obj_t *s_wifi_ip_label = NULL;
static lv_obj_t *s_wifi_rssi_label = NULL;
static lv_obj_t *s_wifi_internet_label = NULL;

static lv_obj_t *s_wifi_scan_button = NULL;
static lv_obj_t *s_wifi_disconnect_button = NULL;
static lv_obj_t *s_wifi_reconnect_button = NULL;
static lv_obj_t *s_wifi_forget_button = NULL;
static lv_obj_t *s_wifi_check_button = NULL;

/* =====================================================
 * WIFI SCAN OBJECTS
 * ===================================================== */

static lv_obj_t *s_wifi_network_list = NULL;
static lv_obj_t *s_wifi_scan_status = NULL;
static lv_obj_t *s_wifi_rescan_button = NULL;
#define UI_WIFI_ROWS 3
static lv_obj_t *s_wifi_rows[UI_WIFI_ROWS];
static lv_obj_t *s_wifi_names[UI_WIFI_ROWS];
static lv_obj_t *s_wifi_details[UI_WIFI_ROWS];
static lv_obj_t *s_wifi_prev = NULL;
static lv_obj_t *s_wifi_next = NULL;
static lv_obj_t *s_wifi_page_label = NULL;
static size_t s_wifi_page = 0;
static void ui_render_wifi_page(void);
static void ui_create_wifi_network_item(size_t slot);

/* =====================================================
 * WIFI PASSWORD OBJECTS
 * ===================================================== */

static lv_obj_t *s_wifi_password_ssid = NULL;
static lv_obj_t *s_wifi_password_input = NULL;
static lv_obj_t *s_wifi_keyboard = NULL;
static lv_obj_t *s_wifi_password_message = NULL;

/* =====================================================
 * WIFI DATA
 * ===================================================== */

static bool s_wifi_updating = false;
static bool s_wifi_list_valid = false;
static bool s_network_selected = false;
static bool s_wifi_enabled = false;
static bool s_wifi_scanning = false;

static ui_wifi_network_t
    s_wifi_networks[UI_WIFI_MAX_NETWORKS];

static size_t s_wifi_network_count = 0;

static ui_wifi_network_t s_selected_network;

/* Temporary Wi-Fi messages */

static uint32_t s_wifi_message_tick = 0;
static bool s_wifi_message_active = false;

#define UI_WIFI_MESSAGE_DURATION_MS 3000

/* =====================================================
 * APPLICATION CALLBACK
 * ===================================================== */

static ui_event_callback_t s_event_callback = NULL;
static void *s_event_user_data = NULL;

/* =====================================================
 * ICON TYPES
 * ===================================================== */

typedef enum {
    UI_ICON_MOTION = 0,
    UI_ICON_TEMPERATURE,
    UI_ICON_OPTICAL,
    UI_ICON_BLUETOOTH,
    UI_ICON_WIFI,
    UI_ICON_OTA
} ui_icon_t;

/* =====================================================
 * UI EVENT EMITTER
 * ===================================================== */

static void ui_emit_event(ui_event_t event)
{
    if (s_event_callback != NULL) {
        s_event_callback(event, s_event_user_data);
    }
}

/* =====================================================
 * EXISTING EVENT CALLBACKS
 * ===================================================== */

static void ui_start_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_START);
}

static void ui_qmi_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_QMI);
}

static void ui_bmp_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_BMP);
}

static void ui_max_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_MAX);
}

static void ui_bluetooth_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_BLUETOOTH);
}

static void ui_back_clicked(lv_event_t *event)
{
    (void)event;

    if (lv_screen_active() == s_wifi_password_screen) {
        ui_clear_wifi_password();
    }

    ui_emit_event(UI_EVENT_BACK);
}

/* =====================================================
 * BLUETOOTH SWITCH CALLBACK
 * ===================================================== */

static void ui_ble_switch_changed(lv_event_t *event)
{
    if (s_ble_updating) {
        return;
    }

    lv_obj_t *sw = lv_event_get_target(event);

    bool enabled = lv_obj_has_state(
        sw,
        LV_STATE_CHECKED
    );

    ui_emit_event(
        enabled
        ? UI_EVENT_BLUETOOTH_ON
        : UI_EVENT_BLUETOOTH_OFF
    );
}

/* =====================================================
 * WIFI EVENT CALLBACKS
 * ===================================================== */

static void ui_wifi_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI);
}

static void ui_ota_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_OTA);
}

static void ui_wifi_scan_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_SCAN);
}

static void ui_wifi_disconnect_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_DISCONNECT);
}

static void ui_wifi_reconnect_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_RECONNECT);
}

static void ui_wifi_forget_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_FORGET);
}

static void ui_wifi_check_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_CHECK_INTERNET);
}

static void ui_wifi_connect_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_WIFI_CONNECT);
}

/* =====================================================
 * WIFI SWITCH CALLBACK
 * ===================================================== */

static void ui_wifi_switch_changed(lv_event_t *event)
{
    if (s_wifi_updating) {
        return;
    }

    lv_obj_t *sw = lv_event_get_target(event);

    bool enabled = lv_obj_has_state(
        sw,
        LV_STATE_CHECKED
    );

    ui_emit_event(
        enabled
        ? UI_EVENT_WIFI_ON
        : UI_EVENT_WIFI_OFF
    );
}

/* =====================================================
 * DASHBOARD SWIPE CALLBACK
 * ===================================================== */

static void ui_dashboard_gesture(lv_event_t *event)
{
    (void)event;

    lv_indev_t *indev = lv_indev_active();

    if (indev == NULL) {
        return;
    }

    lv_dir_t direction =
        lv_indev_get_gesture_dir(indev);

    lv_obj_t *screen = lv_screen_active();

    if (direction == LV_DIR_LEFT &&
        screen == s_menu_screen) {

        lv_indev_wait_release(indev);

        ui_emit_event(UI_EVENT_SWIPE_LEFT);

    } else if (direction == LV_DIR_RIGHT &&
               screen == s_menu_page_2) {

        lv_indev_wait_release(indev);

        ui_emit_event(UI_EVENT_SWIPE_RIGHT);
    }
}

/* =====================================================
 * COMMON SCREEN
 * ===================================================== */

static lv_obj_t *ui_create_screen(void)
{
    lv_obj_t *screen = lv_obj_create(NULL);

    lv_obj_set_size(
        screen,
        UI_SCREEN_SIZE,
        UI_SCREEN_SIZE
    );

    lv_obj_set_style_bg_color(
        screen,
        lv_color_hex(UI_BG_COLOR),
        0
    );

    lv_obj_set_style_bg_opa(
        screen,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_border_width(screen, 0, 0);
    lv_obj_set_style_pad_all(screen, 0, 0);

    lv_obj_set_scrollable(screen, false);

    return screen;
}

/* =====================================================
 * COMMON LABEL
 * ===================================================== */

static lv_obj_t *ui_create_label(
    lv_obj_t *parent,
    const char *text,
    int width,
    int y,
    uint32_t color,
    const lv_font_t *font)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);
    lv_obj_set_width(label, width);

    lv_obj_set_style_text_font(label, font, 0);

    lv_obj_set_style_text_color(
        label,
        lv_color_hex(color),
        0
    );

    lv_obj_set_style_text_align(
        label,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_align(
        label,
        LV_ALIGN_TOP_MID,
        0,
        y
    );

    lv_obj_set_clickable(label, false);

    return label;
}

/* =====================================================
 * COMMON PANEL
 * ===================================================== */

static lv_obj_t *ui_create_panel(
    lv_obj_t *parent,
    int width,
    int height,
    int x,
    int y,
    int radius,
    uint32_t color)
{
    lv_obj_t *panel = lv_obj_create(parent);

    lv_obj_remove_style_all(panel);

    lv_obj_set_size(panel, width, height);
    lv_obj_set_pos(panel, x, y);

    lv_obj_set_style_radius(panel, radius, 0);

    lv_obj_set_style_bg_color(
        panel,
        lv_color_hex(color),
        0
    );

    lv_obj_set_style_bg_opa(
        panel,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_pad_all(panel, 0, 0);

    lv_obj_set_clickable(panel, false);
    lv_obj_set_scrollable(panel, false);

    return panel;
}

/* =====================================================
 * COMMON BORDER
 * ===================================================== */

static void ui_add_border(
    lv_obj_t *obj,
    uint32_t color)
{
    lv_obj_set_style_border_width(obj, 1, 0);

    lv_obj_set_style_border_color(
        obj,
        lv_color_hex(color),
        0
    );

    lv_obj_set_style_border_opa(
        obj,
        LV_OPA_COVER,
        0
    );
}

/* =====================================================
 * COMMON BUTTON
 * ===================================================== */

static lv_obj_t *ui_create_button(
    lv_obj_t *parent,
    const char *text,
    int width,
    int height,
    int y,
    uint32_t bg_color,
    uint32_t text_color,
    const lv_font_t *font,
    lv_event_cb_t callback)
{
    lv_obj_t *button = lv_button_create(parent);

    lv_obj_remove_style_all(button);

    lv_obj_set_size(button, width, height);

    lv_obj_align(
        button,
        LV_ALIGN_TOP_MID,
        0,
        y
    );

    lv_obj_set_style_radius(
        button,
        height / 2,
        0
    );

    lv_obj_set_style_bg_color(
        button,
        lv_color_hex(bg_color),
        0
    );

    lv_obj_set_style_bg_opa(
        button,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_bg_color(
        button,
        lv_color_hex(
            bg_color == UI_PRIMARY_COLOR
            ? 0x20B9D5
            : UI_PRESSED_COLOR
        ),
        LV_STATE_PRESSED
    );

    lv_obj_set_style_pad_all(button, 0, 0);

    lv_obj_set_scrollable(button, false);

    if (callback != NULL) {
        lv_obj_add_event_cb(
            button,
            callback,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    lv_obj_t *label = lv_label_create(button);

    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, font, 0);

    lv_obj_set_style_text_color(
        label,
        lv_color_hex(text_color),
        0
    );

    lv_obj_set_clickable(label, false);
    lv_obj_center(label);

    return button;
}

/* =====================================================
 * BUTTON ENABLE / DISABLE
 * ===================================================== */

static void ui_set_button_enabled(
    lv_obj_t *button,
    bool enabled)
{
    if (button == NULL) {
        return;
    }

    bool disabled = lv_obj_has_state(
        button,
        LV_STATE_DISABLED
    );

    if (enabled && disabled) {

        lv_obj_remove_state(
            button,
            LV_STATE_DISABLED
        );

        lv_obj_set_style_opa(
            button,
            LV_OPA_COVER,
            0
        );

    } else if (!enabled && !disabled) {

        lv_obj_add_state(
            button,
            LV_STATE_DISABLED
        );

        lv_obj_set_style_opa(
            button,
            LV_OPA_50,
            0
        );
    }
}

/* =====================================================
 * COMMON BACK BUTTON
 * ===================================================== */

static void ui_create_back_button(lv_obj_t *parent)
{
    lv_obj_t *button = ui_create_button(
        parent,
        LV_SYMBOL_LEFT " Back",
        120,
        42,
        344,
        UI_CARD_COLOR,
        UI_TEXT_COLOR,
        &lv_font_montserrat_20,
        ui_back_clicked
    );

    ui_add_border(button, UI_BORDER_COLOR);

    lv_obj_add_flag(
        button,
        LV_OBJ_FLAG_GESTURE_BUBBLE
    );
}

/* =====================================================
 * UPDATE LABEL TEXT
 * ===================================================== */

static void ui_update_label(
    lv_obj_t *label,
    const char *text)
{
    if (label == NULL || text == NULL) {
        return;
    }

    if (strcmp(lv_label_get_text(label), text) != 0) {
        lv_label_set_text(label, text);
    }
}

/* =====================================================
 * UPDATE LABEL COLOR
 * ===================================================== */

static void ui_update_label_color(
    lv_obj_t *label,
    uint32_t color)
{
    if (label == NULL) {
        return;
    }

    lv_color_t new_color = lv_color_hex(color);

    if (!lv_color_eq(
            lv_obj_get_style_text_color(label, 0),
            new_color)) {

        lv_obj_set_style_text_color(
            label,
            new_color,
            0
        );
    }
}

/* =====================================================
 * UPDATE LABEL FONT
 * ===================================================== */

static void ui_update_label_font(
    lv_obj_t *label,
    const lv_font_t *font)
{
    if (label == NULL || font == NULL) {
        return;
    }

    if (lv_obj_get_style_text_font(label, 0) != font) {

        lv_obj_set_style_text_font(
            label,
            font,
            0
        );
    }
}

/* =====================================================
 * COMMON VECTOR LINE
 * ===================================================== */

static lv_obj_t *ui_draw_line(
    lv_obj_t *parent,
    const lv_point_precise_t *points,
    uint32_t count,
    uint32_t color,
    int width)
{
    lv_obj_t *line = lv_line_create(parent);

    lv_line_set_points(line, points, count);

    lv_obj_set_style_line_color(
        line,
        lv_color_hex(color),
        0
    );

    lv_obj_set_style_line_width(line, width, 0);

    lv_obj_set_style_line_opa(
        line,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_line_rounded(
        line,
        true,
        0
    );

    lv_obj_set_clickable(line, false);
    lv_obj_set_pos(line, 0, 0);

    return line;
}

/* =====================================================
 * DASHBOARD VECTOR ICONS
 * ===================================================== */

static void ui_draw_icon(
    lv_obj_t *parent,
    ui_icon_t icon,
    uint32_t color)
{
    switch (icon) {

        case UI_ICON_MOTION:
        {
            static const lv_point_precise_t horizontal[] = {
                {3, 20}, {37, 20}
            };

            static const lv_point_precise_t vertical[] = {
                {20, 3}, {20, 37}
            };

            static const lv_point_precise_t diagonal_1[] = {
                {8, 8}, {32, 32}
            };

            static const lv_point_precise_t diagonal_2[] = {
                {8, 32}, {32, 8}
            };

            ui_draw_line(parent, horizontal, 2, color, 3);
            ui_draw_line(parent, vertical, 2, color, 3);
            ui_draw_line(parent, diagonal_1, 2, color, 3);
            ui_draw_line(parent, diagonal_2, 2, color, 3);

            ui_create_panel(
                parent,
                10, 10,
                15, 15,
                LV_RADIUS_CIRCLE,
                color
            );

            break;
        }

        case UI_ICON_TEMPERATURE:
        {
            static const lv_point_precise_t thermometer[] = {
                {14, 24}, {14, 7},
                {16, 3}, {20, 2},
                {24, 3}, {26, 7},
                {26, 24}, {30, 28},
                {30, 33}, {26, 37},
                {20, 39}, {14, 37},
                {10, 33}, {10, 28},
                {14, 24}
            };

            static const lv_point_precise_t mercury[] = {
                {20, 12}, {20, 31}
            };

            ui_draw_line(
                parent,
                thermometer,
                sizeof(thermometer) / sizeof(thermometer[0]),
                color,
                3
            );

            ui_draw_line(parent, mercury, 2, color, 3);

            ui_create_panel(
                parent,
                8, 8,
                16, 27,
                LV_RADIUS_CIRCLE,
                color
            );

            break;
        }

        case UI_ICON_OPTICAL:
        {
            static const lv_point_precise_t heart[] = {
                {20, 36}, {5, 23},
                {2, 16}, {4, 9},
                {9, 5}, {15, 5},
                {20, 11}, {25, 5},
                {31, 5}, {36, 9},
                {38, 16}, {35, 23},
                {20, 36}
            };

            static const lv_point_precise_t pulse[] = {
                {7, 20}, {13, 20},
                {17, 13}, {22, 27},
                {27, 20}, {33, 20}
            };

            ui_draw_line(
                parent,
                heart,
                sizeof(heart) / sizeof(heart[0]),
                color,
                3
            );

            ui_draw_line(
                parent,
                pulse,
                sizeof(pulse) / sizeof(pulse[0]),
                color,
                2
            );

            break;
        }

        case UI_ICON_BLUETOOTH:
        {
            static const lv_point_precise_t bluetooth[] = {
                {20, 2}, {20, 38},
                {33, 27}, {7, 9}
            };

            static const lv_point_precise_t bluetooth_2[] = {
                {20, 2}, {33, 13}, {7, 31}
            };

            ui_draw_line(parent, bluetooth, 4, color, 3);
            ui_draw_line(parent, bluetooth_2, 3, color, 3);

            break;
        }

        case UI_ICON_WIFI:
        {
            static const lv_point_precise_t outer[] = {
                {2, 12}, {8, 7},
                {14, 4}, {20, 3},
                {26, 4}, {32, 7},
                {38, 12}
            };

            static const lv_point_precise_t middle[] = {
                {8, 20}, {14, 16},
                {20, 14}, {26, 16},
                {32, 20}
            };

            static const lv_point_precise_t inner[] = {
                {14, 28}, {20, 24}, {26, 28}
            };

            ui_draw_line(parent, outer, 7, color, 3);
            ui_draw_line(parent, middle, 5, color, 3);
            ui_draw_line(parent, inner, 3, color, 3);

            ui_create_panel(
                parent,
                6, 6,
                17, 33,
                LV_RADIUS_CIRCLE,
                color
            );

            break;
        }

        case UI_ICON_OTA:
        {
            static const lv_point_precise_t arrow[] = {
                {20, 2}, {20, 25}, {12, 17}, {20, 25}, {28, 17}
            };
            static const lv_point_precise_t tray[] = {
                {5, 24}, {5, 36}, {35, 36}, {35, 24}
            };
            ui_draw_line(parent, arrow, 5, color, 3);
            ui_draw_line(parent, tray, 4, color, 3);
            break;
        }
        default:
            break;
    }
}

/* =====================================================
 * DASHBOARD TILE
 * ===================================================== */

static void ui_create_dashboard_tile(
    lv_obj_t *parent,
    int x,
    int y,
    const char *title,
    const char *subtitle,
    uint32_t accent,
    ui_icon_t icon,
    lv_event_cb_t callback)
{
    lv_obj_t *tile = lv_button_create(parent);

    lv_obj_remove_style_all(tile);

    lv_obj_set_size(tile, 128, 106);
    lv_obj_set_pos(tile, x, y);

    lv_obj_set_style_radius(tile, 22, 0);

    lv_obj_set_style_bg_color(
        tile,
        lv_color_hex(UI_CARD_COLOR),
        0
    );

    lv_obj_set_style_bg_opa(
        tile,
        LV_OPA_COVER,
        0
    );

    ui_add_border(tile, UI_BORDER_COLOR);

    lv_obj_set_style_bg_color(
        tile,
        lv_color_hex(UI_PRESSED_COLOR),
        LV_STATE_PRESSED
    );

    lv_obj_set_style_border_color(
        tile,
        lv_color_hex(accent),
        LV_STATE_PRESSED
    );

    lv_obj_set_style_pad_all(tile, 0, 0);

    lv_obj_set_scrollable(tile, false);

    lv_obj_add_flag(
        tile,
        LV_OBJ_FLAG_GESTURE_BUBBLE
    );

    lv_obj_add_event_cb(
        tile,
        callback,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *icon_box = lv_obj_create(tile);

    lv_obj_remove_style_all(icon_box);
    lv_obj_set_size(icon_box, 40, 40);

    lv_obj_align(
        icon_box,
        LV_ALIGN_TOP_MID,
        0,
        8
    );

    lv_obj_set_clickable(icon_box, false);
    lv_obj_set_scrollable(icon_box, false);

    ui_draw_icon(icon_box, icon, accent);

    ui_create_label(
        tile,
        title,
        120,
        49,
        UI_TEXT_COLOR,
        &lv_font_montserrat_22
    );

    ui_create_label(
        tile,
        subtitle,
        124,
        77,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );
}

/* =====================================================
 * PAGE INDICATORS
 * ===================================================== */

static void ui_create_page_indicator(
    lv_obj_t *parent,
    bool second_page)
{
    ui_create_panel(
        parent,
        7, 7,
        194, 333,
        LV_RADIUS_CIRCLE,
        second_page
        ? UI_BORDER_COLOR
        : UI_PRIMARY_COLOR
    );

    ui_create_panel(
        parent,
        7, 7,
        211, 333,
        LV_RADIUS_CIRCLE,
        second_page
        ? UI_PRIMARY_COLOR
        : UI_BORDER_COLOR
    );
}

/* =====================================================
 * SCREEN 1: NEXUS WELCOME
 * ===================================================== */

static void ui_build_home_screen(void)
{
    s_home_screen = ui_create_screen();

    lv_obj_t *ring = lv_obj_create(s_home_screen);

    lv_obj_remove_style_all(ring);
    lv_obj_set_size(ring, 380, 380);
    lv_obj_center(ring);

    lv_obj_set_style_radius(
        ring,
        LV_RADIUS_CIRCLE,
        0
    );

    lv_obj_set_style_bg_opa(
        ring,
        LV_OPA_TRANSP,
        0
    );

    lv_obj_set_style_border_width(ring, 2, 0);

    lv_obj_set_style_border_color(
        ring,
        lv_color_hex(UI_CARD_COLOR),
        0
    );

    lv_obj_set_style_border_opa(
        ring,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_clickable(ring, false);
    lv_obj_set_scrollable(ring, false);

    lv_obj_t *heading = ui_create_label(
        s_home_screen,
        "SMART SYSTEM",
        250,
        48,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    lv_obj_set_style_text_letter_space(
        heading,
        3,
        0
    );

    lv_obj_t *logo = ui_create_panel(
        s_home_screen,
        84, 84,
        164, 93,
        LV_RADIUS_CIRCLE,
        0x132B38
    );

    ui_add_border(logo, UI_PRIMARY_COLOR);

    lv_obj_set_style_border_width(logo, 2, 0);

    static const lv_point_precise_t pulse_points[] = {
        {0, 23}, {14, 23},
        {23, 2}, {37, 45},
        {49, 14}, {58, 23},
        {66, 23}
    };

    lv_obj_t *pulse = ui_draw_line(
        logo,
        pulse_points,
        sizeof(pulse_points) / sizeof(pulse_points[0]),
        UI_PRIMARY_COLOR,
        4
    );

    lv_obj_center(pulse);

    ui_create_label(
        s_home_screen,
        "NEXUS",
        280,
        190,
        UI_TEXT_COLOR,
        &lv_font_montserrat_40
    );

    lv_obj_t *subtitle = ui_create_label(
        s_home_screen,
        "SENSOR HUB",
        260,
        241,
        UI_MUTED_COLOR,
        &lv_font_montserrat_18
    );

    lv_obj_set_style_text_letter_space(
        subtitle,
        3,
        0
    );

    ui_create_button(
        s_home_screen,
        "GET STARTED",
        220,
        56,
        280,
        UI_PRIMARY_COLOR,
        UI_BG_COLOR,
        &lv_font_montserrat_22,
        ui_start_clicked
    );

    ui_create_label(
        s_home_screen,
        "Say \"Start\" or tap",
        220,
        351,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );
}

/* =====================================================
 * SCREEN 2: DASHBOARD PAGE 1
 * ===================================================== */

static void ui_build_menu_screen(void)
{
    s_menu_screen = ui_create_screen();

    ui_create_label(
        s_menu_screen,
        "Dashboard",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    ui_create_label(
        s_menu_screen,
        "NEXUS Sensor Hub",
        250,
        68,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_dashboard_tile(
        s_menu_screen,
        72, 104,
        "QMI",
        "Motion",
        UI_QMI_COLOR,
        UI_ICON_MOTION,
        ui_qmi_clicked
    );

    ui_create_dashboard_tile(
        s_menu_screen,
        212, 104,
        "BMP",
        "Environment",
        UI_BMP_COLOR,
        UI_ICON_TEMPERATURE,
        ui_bmp_clicked
    );

    ui_create_dashboard_tile(
        s_menu_screen,
        72, 222,
        "MAX",
        "Optical",
        UI_MAX_COLOR,
        UI_ICON_OPTICAL,
        ui_max_clicked
    );

    ui_create_dashboard_tile(
        s_menu_screen,
        212, 222,
        "BLE",
        "Bluetooth",
        UI_BLE_COLOR,
        UI_ICON_BLUETOOTH,
        ui_bluetooth_clicked
    );

    ui_create_page_indicator(
        s_menu_screen,
        false
    );

    ui_create_back_button(s_menu_screen);

    lv_obj_add_event_cb(
        s_menu_screen,
        ui_dashboard_gesture,
        LV_EVENT_GESTURE,
        NULL
    );
}

/* =====================================================
 * SCREEN 3: DASHBOARD PAGE 2
 * ===================================================== */

static void ui_build_menu_page_2(void)
{
    s_menu_page_2 = ui_create_screen();

    ui_create_label(
        s_menu_page_2,
        "Dashboard",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    ui_create_label(
        s_menu_page_2,
        "NEXUS Sensor Hub",
        250,
        68,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_dashboard_tile(
        s_menu_page_2,
        72, 104,
        "Wi-Fi",
        "Network",
        UI_WIFI_COLOR,
        UI_ICON_WIFI,
        ui_wifi_clicked
    );

    ui_create_dashboard_tile(
        s_menu_page_2,
        212, 104,
        "OTA",
        "Firmware",
        UI_PRIMARY_COLOR,
        UI_ICON_OTA,
        ui_ota_clicked
    );

    ui_create_label(
        s_menu_page_2,
        "Swipe right for sensors",
        280,
        278,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_page_indicator(
        s_menu_page_2,
        true
    );

    ui_create_back_button(s_menu_page_2);

    lv_obj_add_event_cb(
        s_menu_page_2,
        ui_dashboard_gesture,
        LV_EVENT_GESTURE,
        NULL
    );
}

/* =====================================================
 * QMI MOTION CARD
 * ===================================================== */

static void ui_create_motion_card(
    lv_obj_t *parent,
    int y,
    const char *title,
    uint32_t accent,
    lv_obj_t **value_labels)
{
    lv_obj_t *card = ui_create_panel(
        parent,
        294, 108,
        59, y,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(card, UI_BORDER_COLOR);

    ui_create_label(
        card,
        title,
        280,
        9,
        accent,
        &lv_font_montserrat_16
    );

    static const char *axis_names[3] = {
        "X", "Y", "Z"
    };

    for (int i = 0; i < 3; i++) {

        int x = 4 + i * 95;

        lv_obj_t *axis_label = ui_create_label(
            card,
            axis_names[i],
            92,
            34,
            UI_MUTED_COLOR,
            &lv_font_montserrat_16
        );

        lv_obj_align(
            axis_label,
            LV_ALIGN_TOP_LEFT,
            x,
            34
        );

        value_labels[i] = ui_create_label(
            card,
            "--",
            92,
            60,
            UI_TEXT_COLOR,
            &lv_font_montserrat_24
        );

        lv_obj_align(
            value_labels[i],
            LV_ALIGN_TOP_LEFT,
            x,
            60
        );

        lv_label_set_long_mode(
            value_labels[i],
            LV_LABEL_LONG_CLIP
        );
    }

    ui_create_panel(
        card,
        1, 54,
        98, 37,
        0,
        UI_BORDER_COLOR
    );

    ui_create_panel(
        card,
        1, 54,
        193, 37,
        0,
        UI_BORDER_COLOR
    );
}

/* =====================================================
 * SCREEN 4: QMI8658
 * ===================================================== */

static void ui_build_qmi_screen(void)
{
    s_qmi_screen = ui_create_screen();

    ui_create_label(
        s_qmi_screen,
        "Motion",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_qmi_status_label = ui_create_label(
        s_qmi_screen,
        "QMI8658 - Waiting",
        280,
        66,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_motion_card(
        s_qmi_screen,
        101,
        "ACCELEROMETER",
        UI_QMI_COLOR,
        s_accel_labels
    );

    ui_create_motion_card(
        s_qmi_screen,
        219,
        "GYROSCOPE",
        UI_BMP_COLOR,
        s_gyro_labels
    );

    ui_create_back_button(s_qmi_screen);
}

/* =====================================================
 * SCREEN 5: BMP280
 * ===================================================== */

static void ui_build_bmp_screen(void)
{
    s_bmp_screen = ui_create_screen();

    ui_create_label(
        s_bmp_screen,
        "Environment",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_bmp_status_label = ui_create_label(
        s_bmp_screen,
        "BMP280 - Waiting",
        280,
        66,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    /* Temperature card */

    lv_obj_t *temperature_card = ui_create_panel(
        s_bmp_screen,
        294, 126,
        59, 101,
        22,
        UI_CARD_COLOR
    );

    ui_add_border(
        temperature_card,
        UI_BORDER_COLOR
    );

    lv_obj_t *icon_box = lv_obj_create(
        temperature_card
    );

    lv_obj_remove_style_all(icon_box);
    lv_obj_set_size(icon_box, 40, 40);
    lv_obj_set_pos(icon_box, 12, 8);

    lv_obj_set_clickable(icon_box, false);
    lv_obj_set_scrollable(icon_box, false);

    ui_draw_icon(
        icon_box,
        UI_ICON_TEMPERATURE,
        UI_BMP_COLOR
    );

    lv_obj_t *temperature_title = ui_create_label(
        temperature_card,
        "TEMPERATURE",
        220,
        10,
        UI_BMP_COLOR,
        &lv_font_montserrat_16
    );

    lv_obj_align(
        temperature_title,
        LV_ALIGN_TOP_LEFT,
        55,
        10
    );

    s_bmp_temperature_label = ui_create_label(
        temperature_card,
        "--",
        210,
        38,
        UI_TEXT_COLOR,
        &lv_font_montserrat_48
    );

    lv_obj_align(
        s_bmp_temperature_label,
        LV_ALIGN_TOP_LEFT,
        10,
        38
    );

    lv_label_set_long_mode(
        s_bmp_temperature_label,
        LV_LABEL_LONG_CLIP
    );

    lv_obj_t *temperature_unit = ui_create_label(
        temperature_card,
        "\xC2\xB0" "C",
        54,
        59,
        UI_BMP_COLOR,
        &lv_font_montserrat_24
    );

    lv_obj_align(
        temperature_unit,
        LV_ALIGN_TOP_LEFT,
        226,
        59
    );

    s_bmp_hint_label = ui_create_label(
        temperature_card,
        "Waiting for sensor data",
        280,
        102,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );

    /* Pressure card */

    lv_obj_t *pressure_card = ui_create_panel(
        s_bmp_screen,
        294, 91,
        59, 239,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(
        pressure_card,
        UI_BORDER_COLOR
    );

    ui_create_label(
        pressure_card,
        "AIR PRESSURE",
        280,
        8,
        UI_PRIMARY_COLOR,
        &lv_font_montserrat_16
    );

    s_bmp_pressure_label = ui_create_label(
        pressure_card,
        "--",
        210,
        33,
        UI_TEXT_COLOR,
        &lv_font_montserrat_36
    );

    lv_obj_align(
        s_bmp_pressure_label,
        LV_ALIGN_TOP_LEFT,
        10,
        33
    );

    lv_label_set_long_mode(
        s_bmp_pressure_label,
        LV_LABEL_LONG_CLIP
    );

    lv_obj_t *pressure_unit = ui_create_label(
        pressure_card,
        "hPa",
        60,
        48,
        UI_MUTED_COLOR,
        &lv_font_montserrat_18
    );

    lv_obj_align(
        pressure_unit,
        LV_ALIGN_TOP_LEFT,
        224,
        48
    );

    ui_create_back_button(s_bmp_screen);
}

/* =====================================================
 * MAX30100 OPTICAL CARD
 * ===================================================== */

static void ui_create_optical_card(
    lv_obj_t *parent,
    int y,
    const char *title,
    uint32_t accent,
    lv_obj_t **value_label,
    lv_obj_t **hint_label)
{
    lv_obj_t *card = ui_create_panel(
        parent,
        294, 108,
        59, y,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(card, UI_BORDER_COLOR);

    ui_create_panel(
        card,
        14, 14,
        21, 17,
        LV_RADIUS_CIRCLE,
        accent
    );

    lv_obj_t *heading = ui_create_label(
        card,
        title,
        240,
        13,
        accent,
        &lv_font_montserrat_16
    );

    lv_obj_align(
        heading,
        LV_ALIGN_TOP_LEFT,
        42,
        13
    );

    *value_label = ui_create_label(
        card,
        "--",
        270,
        34,
        UI_TEXT_COLOR,
        &lv_font_montserrat_40
    );

    lv_label_set_long_mode(
        *value_label,
        LV_LABEL_LONG_CLIP
    );

    *hint_label = ui_create_label(
        card,
        "Waiting for sensor data",
        270,
        86,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );
}

/* =====================================================
 * SCREEN 6: MAX30100
 * ===================================================== */

static void ui_build_max_screen(void)
{
    s_max_screen = ui_create_screen();

    ui_create_label(
        s_max_screen,
        "Optical Sensor",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_max_status_label = ui_create_label(
        s_max_screen,
        "MAX30100 - Waiting",
        280,
        66,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_optical_card(
        s_max_screen,
        101,
        "RED CHANNEL",
        UI_MAX_COLOR,
        &s_max_red_label,
        &s_max_red_hint
    );

    ui_create_optical_card(
        s_max_screen,
        219,
        "INFRARED CHANNEL",
        UI_MAX_IR_COLOR,
        &s_max_ir_label,
        &s_max_ir_hint
    );

    ui_create_back_button(s_max_screen);
}

/* =====================================================
 * COMMON SWITCH STYLE
 * ===================================================== */

static void ui_style_switch(
    lv_obj_t *sw,
    uint32_t accent)
{
    lv_obj_set_size(sw, 58, 30);

    lv_obj_set_style_bg_color(
        sw,
        lv_color_hex(UI_BORDER_COLOR),
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_opa(
        sw,
        LV_OPA_COVER,
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_color(
        sw,
        lv_color_hex(accent),
        LV_PART_INDICATOR | LV_STATE_CHECKED
    );

    lv_obj_set_style_bg_opa(
        sw,
        LV_OPA_COVER,
        LV_PART_INDICATOR | LV_STATE_CHECKED
    );

    lv_obj_set_style_bg_color(
        sw,
        lv_color_hex(UI_TEXT_COLOR),
        LV_PART_KNOB
    );

    lv_obj_set_style_bg_opa(
        sw,
        LV_OPA_COVER,
        LV_PART_KNOB
    );
}

/* =====================================================
 * SCREEN 7: BLUETOOTH
 * ===================================================== */

static void ui_build_bluetooth_screen(void)
{
    s_bluetooth_screen = ui_create_screen();

    ui_create_label(
        s_bluetooth_screen,
        "Bluetooth",
        280,
        30,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_ble_logo = ui_create_panel(
        s_bluetooth_screen,
        80, 80,
        166, 72,
        LV_RADIUS_CIRCLE,
        0x142A49
    );

    ui_add_border(s_ble_logo, UI_BLE_COLOR);

    lv_obj_set_style_border_width(
        s_ble_logo,
        2,
        0
    );

    static const lv_point_precise_t bluetooth_large[] = {
        {27, 2}, {27, 52},
        {45, 37}, {9, 12}
    };

    static const lv_point_precise_t bluetooth_large_2[] = {
        {27, 2}, {45, 17}, {9, 42}
    };

    lv_obj_t *icon_box = lv_obj_create(s_ble_logo);

    lv_obj_remove_style_all(icon_box);
    lv_obj_set_size(icon_box, 54, 54);
    lv_obj_center(icon_box);

    lv_obj_set_clickable(icon_box, false);
    lv_obj_set_scrollable(icon_box, false);

    ui_draw_line(
        icon_box,
        bluetooth_large,
        4,
        UI_BLE_COLOR,
        4
    );

    ui_draw_line(
        icon_box,
        bluetooth_large_2,
        3,
        UI_BLE_COLOR,
        4
    );

    ui_create_label(
        s_bluetooth_screen,
        "ESP32_SENSOR",
        280,
        158,
        UI_TEXT_COLOR,
        &lv_font_montserrat_22
    );

    s_ble_status_label = ui_create_label(
        s_bluetooth_screen,
        "Initializing...",
        280,
        188,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    lv_obj_t *control_card = ui_create_panel(
        s_bluetooth_screen,
        294, 55,
        59, 218,
        18,
        UI_CARD_COLOR
    );

    ui_add_border(control_card, UI_BORDER_COLOR);

    lv_obj_t *control_label = ui_create_label(
        control_card,
        "Bluetooth",
        150,
        16,
        UI_TEXT_COLOR,
        &lv_font_montserrat_18
    );

    lv_obj_set_style_text_align(
        control_label,
        LV_TEXT_ALIGN_LEFT,
        0
    );

    lv_obj_align(
        control_label,
        LV_ALIGN_LEFT_MID,
        18,
        0
    );

    s_ble_switch = lv_switch_create(control_card);

    ui_style_switch(
        s_ble_switch,
        UI_SUCCESS_COLOR
    );

    lv_obj_align(
        s_ble_switch,
        LV_ALIGN_RIGHT_MID,
        -18,
        0
    );

    lv_obj_add_state(
        s_ble_switch,
        LV_STATE_DISABLED
    );

    lv_obj_add_event_cb(
        s_ble_switch,
        ui_ble_switch_changed,
        LV_EVENT_VALUE_CHANGED,
        NULL
    );

    lv_obj_t *data_card = ui_create_panel(
        s_bluetooth_screen,
        256, 52,
        78, 284,
        16,
        UI_CARD_COLOR
    );

    ui_add_border(data_card, UI_BORDER_COLOR);

    ui_create_label(
        data_card,
        "QMI NOTIFICATIONS",
        240,
        5,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );

    s_ble_data_label = ui_create_label(
        data_card,
        "Waiting for BLE",
        240,
        25,
        UI_TEXT_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_back_button(s_bluetooth_screen);
}

/* =====================================================
 * SCREEN 8: WIFI SETTINGS
 * ===================================================== */

static void ui_build_wifi_screen(void)
{
    s_wifi_screen = ui_create_screen();

    ui_create_label(
        s_wifi_screen,
        "Wi-Fi",
        250,
        25,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_wifi_status_label = ui_create_label(
        s_wifi_screen,
        "Initializing...",
        280,
        59,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    lv_label_set_long_mode(
        s_wifi_status_label,
        LV_LABEL_LONG_CLIP
    );

    /* Wi-Fi control card */

    lv_obj_t *control = ui_create_panel(
        s_wifi_screen,
        270, 44,
        71, 84,
        15,
        UI_CARD_COLOR
    );

    ui_add_border(control, UI_BORDER_COLOR);

    lv_obj_t *control_label = ui_create_label(
        control,
        "Wi-Fi",
        100,
        10,
        UI_TEXT_COLOR,
        &lv_font_montserrat_18
    );

    lv_obj_set_style_text_align(
        control_label,
        LV_TEXT_ALIGN_LEFT,
        0
    );

    lv_obj_align(
        control_label,
        LV_ALIGN_LEFT_MID,
        12,
        0
    );

    s_wifi_switch = lv_switch_create(control);

    ui_style_switch(
        s_wifi_switch,
        UI_WIFI_COLOR
    );

    lv_obj_align(
        s_wifi_switch,
        LV_ALIGN_RIGHT_MID,
        -12,
        0
    );

    lv_obj_add_state(
        s_wifi_switch,
        LV_STATE_DISABLED
    );

    lv_obj_add_event_cb(
        s_wifi_switch,
        ui_wifi_switch_changed,
        LV_EVENT_VALUE_CHANGED,
        NULL
    );

    /* Network information card */

    lv_obj_t *network_card = ui_create_panel(
        s_wifi_screen,
        300, 98,
        56, 136,
        16,
        UI_CARD_COLOR
    );

    ui_add_border(network_card, UI_BORDER_COLOR);

    s_wifi_ssid_label = ui_create_label(
        network_card,
        "Network: --",
        280,
        8,
        UI_TEXT_COLOR,
        &lv_font_montserrat_16
    );

    lv_label_set_long_mode(
        s_wifi_ssid_label,
        LV_LABEL_LONG_CLIP
    );

    s_wifi_ip_label = ui_create_label(
        network_card,
        "IP: --",
        280,
        30,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    s_wifi_rssi_label = ui_create_label(
        network_card,
        "Signal: --",
        280,
        52,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );

    s_wifi_internet_label = ui_create_label(
        network_card,
        "Internet: Unknown",
        280,
        73,
        UI_MUTED_COLOR,
        &lv_font_montserrat_14
    );

    /* Scan networks */

    s_wifi_scan_button = ui_create_button(
        s_wifi_screen,
        "Scan Networks",
        220,
        36,
        241,
        UI_WIFI_COLOR,
        UI_BG_COLOR,
        &lv_font_montserrat_16,
        ui_wifi_scan_clicked
    );

    /* Disconnect */

    s_wifi_disconnect_button = ui_create_button(
        s_wifi_screen,
        "Disconnect",
        130,
        28,
        283,
        UI_CARD_COLOR,
        UI_TEXT_COLOR,
        &lv_font_montserrat_14,
        ui_wifi_disconnect_clicked
    );

    lv_obj_align(
        s_wifi_disconnect_button,
        LV_ALIGN_TOP_LEFT,
        72,
        283
    );

    /* Reconnect */

    s_wifi_reconnect_button = ui_create_button(
        s_wifi_screen,
        "Reconnect",
        130,
        28,
        283,
        UI_CARD_COLOR,
        UI_TEXT_COLOR,
        &lv_font_montserrat_14,
        ui_wifi_reconnect_clicked
    );

    lv_obj_align(
        s_wifi_reconnect_button,
        LV_ALIGN_TOP_LEFT,
        210,
        283
    );

    /* Forget saved network */

    s_wifi_forget_button = ui_create_button(
        s_wifi_screen,
        "Forget",
        90,
        26,
        315,
        UI_CARD_COLOR,
        UI_MAX_COLOR,
        &lv_font_montserrat_14,
        ui_wifi_forget_clicked
    );

    lv_obj_align(
        s_wifi_forget_button,
        LV_ALIGN_TOP_LEFT,
        110,
        315
    );

    /* Internet connectivity test */

    s_wifi_check_button = ui_create_button(
        s_wifi_screen,
        "Test Net",
        90,
        26,
        315,
        UI_CARD_COLOR,
        UI_WIFI_COLOR,
        &lv_font_montserrat_14,
        ui_wifi_check_clicked
    );

    lv_obj_align(
        s_wifi_check_button,
        LV_ALIGN_TOP_LEFT,
        212,
        315
    );

    ui_set_button_enabled(s_wifi_scan_button, false);
    ui_set_button_enabled(s_wifi_disconnect_button, false);
    ui_set_button_enabled(s_wifi_reconnect_button, false);
    ui_set_button_enabled(s_wifi_forget_button, false);
    ui_set_button_enabled(s_wifi_check_button, false);

    ui_create_back_button(s_wifi_screen);
}

/* =====================================================
 * NETWORK SELECTION CALLBACK
 * ===================================================== */

static void ui_wifi_network_clicked(lv_event_t *event)
{
    if (!s_wifi_enabled || s_wifi_scanning) {
        return;
    }

    if (!s_wifi_list_valid || lv_screen_active() != s_wifi_scan_screen) {
        return;
    }
    size_t slot = (size_t)(uintptr_t)lv_event_get_user_data(event);
    if (slot >= UI_WIFI_ROWS) return;
    size_t index = s_wifi_page * UI_WIFI_ROWS + slot;

    if (index >= s_wifi_network_count) {
        return;
    }

    if (!s_wifi_networks[index].supported) {

        ui_set_wifi_message(
            "Unsupported security",
            true
        );

        return;
    }

    s_selected_network = s_wifi_networks[index];

    s_network_selected = true;

    ui_emit_event(
        UI_EVENT_WIFI_NETWORK_SELECTED
    );
}

/* =====================================================
 * SCREEN 9: WIFI SCAN
 * ===================================================== */

static void ui_wifi_prev_clicked(lv_event_t *event)
{
    (void)event;
    if (s_wifi_page > 0 && s_wifi_list_valid && !s_wifi_scanning) {
        --s_wifi_page;
        ui_render_wifi_page();
    }
}

static void ui_wifi_next_clicked(lv_event_t *event)
{
    (void)event;
    if (s_wifi_list_valid && !s_wifi_scanning &&
        (s_wifi_page + 1) * UI_WIFI_ROWS < s_wifi_network_count) {
        ++s_wifi_page;
        ui_render_wifi_page();
    }
}

static void ui_build_wifi_scan_screen(void)
{
    s_wifi_scan_screen = ui_create_screen();

    ui_create_label(
        s_wifi_scan_screen,
        "Networks",
        270,
        25,
        UI_TEXT_COLOR,
        &lv_font_montserrat_28
    );

    s_wifi_scan_status = ui_create_label(
        s_wifi_scan_screen,
        "Scan nearby Wi-Fi",
        280,
        62,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    lv_label_set_long_mode(
        s_wifi_scan_status,
        LV_LABEL_LONG_CLIP
    );

    s_wifi_network_list = lv_obj_create(
        s_wifi_scan_screen
    );

    lv_obj_remove_style_all(
        s_wifi_network_list
    );

    lv_obj_set_size(
        s_wifi_network_list,
        292,
        216
    );

    lv_obj_set_pos(
        s_wifi_network_list,
        60,
        88
    );

    lv_obj_set_style_bg_opa(
        s_wifi_network_list,
        LV_OPA_TRANSP,
        0
    );

    lv_obj_set_style_pad_all(s_wifi_network_list, 0, 0);
    lv_obj_set_scrollable(s_wifi_network_list, false);
    lv_obj_set_scrollbar_mode(s_wifi_network_list, LV_SCROLLBAR_MODE_OFF);
    for (size_t i = 0; i < UI_WIFI_ROWS; ++i) {
        ui_create_wifi_network_item(i);
    }
    s_wifi_prev = ui_create_button(s_wifi_scan_screen, "Prev", 75, 28,
        276, UI_CARD_COLOR, UI_TEXT_COLOR, &lv_font_montserrat_14,
        ui_wifi_prev_clicked);
    lv_obj_align(s_wifi_prev, LV_ALIGN_TOP_LEFT, 76, 276);
    s_wifi_next = ui_create_button(s_wifi_scan_screen, "Next", 75, 28,
        276, UI_CARD_COLOR, UI_TEXT_COLOR, &lv_font_montserrat_14,
        ui_wifi_next_clicked);
    lv_obj_align(s_wifi_next, LV_ALIGN_TOP_LEFT, 261, 276);
    s_wifi_page_label = ui_create_label(s_wifi_scan_screen, "--", 100,
        282, UI_MUTED_COLOR, &lv_font_montserrat_14);
    ui_render_wifi_page();

    s_wifi_rescan_button = ui_create_button(
        s_wifi_scan_screen,
        "Refresh Scan",
        190,
        32,
        308,
        UI_CARD_COLOR,
        UI_WIFI_COLOR,
        &lv_font_montserrat_16,
        ui_wifi_scan_clicked
    );

    ui_set_button_enabled(
        s_wifi_rescan_button,
        false
    );

    ui_create_back_button(s_wifi_scan_screen);
}

/* =====================================================
 * CREATE WIFI NETWORK LIST ITEM
 * ===================================================== */

static void ui_create_wifi_network_item(size_t slot)
{
    lv_obj_t *button = lv_button_create(s_wifi_network_list);
    s_wifi_rows[slot] = button;
    if (button == NULL) return;
    lv_obj_remove_style_all(button);
    lv_obj_set_size(button, 280, 54);
    lv_obj_set_pos(button, 6, (int)(slot * 62));
    lv_obj_set_style_radius(button, 12, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(UI_CARD_COLOR), 0);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(UI_PRESSED_COLOR), LV_STATE_PRESSED);
    lv_obj_set_style_pad_all(button, 0, 0);
    lv_obj_set_scrollable(button, false);
    ui_add_border(button, UI_BORDER_COLOR);
    s_wifi_names[slot] = ui_create_label(button, "", 252, 5,
        UI_TEXT_COLOR, &lv_font_montserrat_16);
    lv_label_set_long_mode(s_wifi_names[slot], LV_LABEL_LONG_CLIP);
    s_wifi_details[slot] = ui_create_label(button, "", 252, 29,
        UI_WIFI_COLOR, &lv_font_montserrat_14);
    lv_label_set_long_mode(s_wifi_details[slot], LV_LABEL_LONG_CLIP);
    lv_obj_add_event_cb(button, ui_wifi_network_clicked, LV_EVENT_CLICKED,
        (void *)(uintptr_t)slot);
    lv_obj_add_flag(button, LV_OBJ_FLAG_HIDDEN);
}

static void ui_render_wifi_page(void)
{
    size_t pages = (s_wifi_network_count + UI_WIFI_ROWS - 1) / UI_WIFI_ROWS;
    if (pages == 0 || s_wifi_page >= pages) s_wifi_page = 0;
    bool ready = s_wifi_list_valid && s_wifi_enabled && !s_wifi_scanning;
    for (size_t slot = 0; slot < UI_WIFI_ROWS; ++slot) {
        lv_obj_t *row = s_wifi_rows[slot];
        if (row == NULL) continue;
        size_t index = s_wifi_page * UI_WIFI_ROWS + slot;
        if (!ready || index >= s_wifi_network_count) {
            lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const ui_wifi_network_t *network = &s_wifi_networks[index];
        char details[64];
        snprintf(details, sizeof(details), "%s | %d dBm",
            !network->supported ? "Unsupported" :
            network->password_required ? "Secured" : "Open", (int)network->rssi);
        ui_update_label(s_wifi_names[slot], network->ssid[0] ? network->ssid : "(Hidden network)");
        ui_update_label_color(s_wifi_names[slot], network->supported ? UI_TEXT_COLOR : UI_MUTED_COLOR);
        ui_update_label(s_wifi_details[slot], details);
        ui_update_label_color(s_wifi_details[slot], network->supported ? UI_WIFI_COLOR : UI_MAX_COLOR);
        ui_set_button_enabled(row, network->ssid[0] != '\0');
        lv_obj_remove_flag(row, LV_OBJ_FLAG_HIDDEN);
    }
    ui_set_button_enabled(s_wifi_prev, ready && s_wifi_page > 0);
    ui_set_button_enabled(s_wifi_next, ready && s_wifi_page + 1 < pages);
    char page_text[32];
    if (ready && pages > 0) {
        snprintf(page_text, sizeof(page_text), "%u / %u", (unsigned)(s_wifi_page + 1), (unsigned)pages);
    } else {
        snprintf(page_text, sizeof(page_text), "%s", ready ? "0 / 0" : "--");
    }
    ui_update_label(s_wifi_page_label, page_text);
}

/* =====================================================
 * WIFI KEYBOARD CALLBACK
 * ===================================================== */

static void ui_wifi_keyboard_event(lv_event_t *event)
{
    lv_event_code_t code = lv_event_get_code(event);

    if (code == LV_EVENT_READY) {

        ui_emit_event(UI_EVENT_WIFI_CONNECT);

    } else if (code == LV_EVENT_CANCEL) {

        ui_clear_wifi_password();

        ui_emit_event(UI_EVENT_BACK);
    }
}

/* =====================================================
 * SCREEN 10: WIFI PASSWORD
 * ===================================================== */

static void ui_build_wifi_password_screen(void)
{
    s_wifi_password_screen = ui_create_screen();

    ui_create_label(
        s_wifi_password_screen,
        "Password",
        260,
        25,
        UI_TEXT_COLOR,
        &lv_font_montserrat_24
    );

    s_wifi_password_ssid = ui_create_label(
        s_wifi_password_screen,
        "Select Network",
        230,
        58,
        UI_WIFI_COLOR,
        &lv_font_montserrat_16
    );

    lv_label_set_long_mode(
        s_wifi_password_ssid,
        LV_LABEL_LONG_CLIP
    );

    /* Password input */

    s_wifi_password_input = lv_textarea_create(
        s_wifi_password_screen
    );

    lv_obj_set_size(
        s_wifi_password_input,
        250,
        40
    );

    lv_obj_align(
        s_wifi_password_input,
        LV_ALIGN_TOP_MID,
        0,
        85
    );

    lv_textarea_set_one_line(
        s_wifi_password_input,
        true
    );

    lv_textarea_set_password_mode(
        s_wifi_password_input,
        true
    );

    lv_textarea_set_password_show_time(
        s_wifi_password_input,
        0
    );

    lv_textarea_set_max_length(
        s_wifi_password_input,
        UI_WIFI_PASSWORD_SIZE - 1
    );

    lv_textarea_set_placeholder_text(
        s_wifi_password_input,
        "Enter Wi-Fi password"
    );

    lv_obj_set_style_bg_color(
        s_wifi_password_input,
        lv_color_hex(UI_CARD_COLOR),
        0
    );

    lv_obj_set_style_text_color(
        s_wifi_password_input,
        lv_color_hex(UI_TEXT_COLOR),
        0
    );

    lv_obj_set_style_text_font(
        s_wifi_password_input,
        &lv_font_montserrat_16,
        0
    );

    lv_obj_set_style_border_color(
        s_wifi_password_input,
        lv_color_hex(UI_WIFI_COLOR),
        0
    );

    lv_obj_set_style_radius(
        s_wifi_password_input,
        10,
        0
    );

    /* Touchscreen keyboard */

    s_wifi_keyboard = lv_keyboard_create(
        s_wifi_password_screen
    );

    lv_obj_set_size(
        s_wifi_keyboard,
        304,
        174
    );

    lv_obj_align(
        s_wifi_keyboard,
        LV_ALIGN_TOP_MID,
        0,
        130
    );

    lv_keyboard_set_textarea(
        s_wifi_keyboard,
        s_wifi_password_input
    );

    lv_keyboard_set_mode(
        s_wifi_keyboard,
        LV_KEYBOARD_MODE_TEXT_LOWER
    );

    lv_obj_set_style_bg_color(
        s_wifi_keyboard,
        lv_color_hex(UI_BG_COLOR),
        LV_PART_MAIN
    );

    lv_obj_set_style_border_width(
        s_wifi_keyboard,
        0,
        LV_PART_MAIN
    );

    lv_obj_set_style_pad_all(
        s_wifi_keyboard,
        2,
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_color(
        s_wifi_keyboard,
        lv_color_hex(UI_CARD_COLOR),
        LV_PART_ITEMS
    );

    lv_obj_set_style_text_color(
        s_wifi_keyboard,
        lv_color_hex(UI_TEXT_COLOR),
        LV_PART_ITEMS
    );

    lv_obj_set_style_text_font(
        s_wifi_keyboard,
        &lv_font_montserrat_14,
        LV_PART_ITEMS
    );

    lv_obj_set_style_radius(
        s_wifi_keyboard,
        5,
        LV_PART_ITEMS
    );

    lv_obj_add_event_cb(
        s_wifi_keyboard,
        ui_wifi_keyboard_event,
        LV_EVENT_READY,
        NULL
    );

    lv_obj_add_event_cb(
        s_wifi_keyboard,
        ui_wifi_keyboard_event,
        LV_EVENT_CANCEL,
        NULL
    );

    /* Password validation message */

    s_wifi_password_message = ui_create_label(
        s_wifi_password_screen,
        "",
        260,
        307,
        UI_MAX_COLOR,
        &lv_font_montserrat_14
    );

    lv_label_set_long_mode(
        s_wifi_password_message,
        LV_LABEL_LONG_CLIP
    );

    /* Connect button */

    lv_obj_t *connect_button = ui_create_button(
        s_wifi_password_screen,
        "Connect",
        96,
        38,
        329,
        UI_WIFI_COLOR,
        UI_BG_COLOR,
        &lv_font_montserrat_16,
        ui_wifi_connect_clicked
    );

    lv_obj_align(
        connect_button,
        LV_ALIGN_TOP_LEFT,
        210,
        329
    );

    /* Cancel button */

    lv_obj_t *cancel_button = ui_create_button(
        s_wifi_password_screen,
        "Cancel",
        96,
        38,
        329,
        UI_CARD_COLOR,
        UI_TEXT_COLOR,
        &lv_font_montserrat_16,
        ui_back_clicked
    );

    lv_obj_align(
        cancel_button,
        LV_ALIGN_TOP_LEFT,
        106,
        329
    );
}


/* =====================================================
 * OTA SCREEN - LAZY ALLOCATION, GUI TASK ONLY
 * ===================================================== */

static void ui_ota_apply_controls(void)
{
    if (s_ota_screen == NULL) return;
    ui_set_button_enabled(s_ota_check_button, s_ota_connected && !s_ota_busy);
    ui_set_button_enabled(s_ota_start_button,
        s_ota_connected && !s_ota_busy && s_ota_available);
    ui_set_button_enabled(s_ota_back_button, !s_ota_busy);
}

static void ui_ota_check_clicked(lv_event_t *event)
{
    (void)event;
    if (s_ota_busy || !s_ota_connected) return;
    s_ota_message_override = false;
    ui_emit_event(UI_EVENT_OTA_CHECK);
}

static void ui_ota_start_clicked(lv_event_t *event)
{
    (void)event;
    if (s_ota_busy || !s_ota_connected || !s_ota_available) return;
    s_ota_message_override = false;
    ui_emit_event(UI_EVENT_OTA_START);
}

static void ui_ota_back_clicked(lv_event_t *event)
{
    (void)event;
    if (!s_ota_busy) ui_emit_event(UI_EVENT_BACK);
}

static void ui_build_ota_screen(void)
{
    s_ota_screen = ui_create_screen();
    if (s_ota_screen == NULL) return;

    ui_create_label(s_ota_screen, "Software Update", 245, 43,
        UI_TEXT_COLOR, &lv_font_montserrat_24);
    s_ota_network_label = ui_create_label(s_ota_screen,
        "Connect to Wi-Fi first", 270, 76,
        UI_MUTED_COLOR, &lv_font_montserrat_16);

    ui_create_panel(s_ota_screen, 280, 78, 66, 100, 15, UI_CARD_COLOR);
    s_ota_current_label = ui_create_label(s_ota_screen, "Installed: --", 260, 111,
        UI_TEXT_COLOR, &lv_font_montserrat_18);
    s_ota_latest_label = ui_create_label(s_ota_screen, "Latest: Not checked", 260, 144,
        UI_MUTED_COLOR, &lv_font_montserrat_18);
    lv_label_set_long_mode(s_ota_current_label, LV_LABEL_LONG_MODE_CLIP);
    lv_label_set_long_mode(s_ota_latest_label, LV_LABEL_LONG_MODE_CLIP);

    s_ota_notes_label = ui_create_label(s_ota_screen, "", 280, 184,
        UI_MUTED_COLOR, &lv_font_montserrat_14);
    lv_label_set_long_mode(s_ota_notes_label, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_height(s_ota_notes_label, 54);
    lv_obj_set_scrollable(s_ota_notes_label, false);

    s_ota_progress_label = ui_create_label(s_ota_screen, "0%", 260, 183,
        UI_PRIMARY_COLOR, &lv_font_montserrat_24);
    s_ota_progress_track = ui_create_panel(s_ota_screen, 260, 12, 76, 215,
        6, UI_BORDER_COLOR);
    s_ota_progress_fill = ui_create_panel(s_ota_progress_track, 1, 12, 0, 0,
        6, UI_PRIMARY_COLOR);
    s_ota_bytes_label = ui_create_label(s_ota_screen, "", 270, 230,
        UI_MUTED_COLOR, &lv_font_montserrat_14);
    lv_obj_set_hidden(s_ota_progress_label, true);
    lv_obj_set_hidden(s_ota_progress_track, true);
    lv_obj_set_hidden(s_ota_progress_fill, true);
    lv_obj_set_hidden(s_ota_bytes_label, true);

    s_ota_message_label = ui_create_label(s_ota_screen, "Check for updates", 280, 250,
        UI_MUTED_COLOR, &lv_font_montserrat_14);
    lv_label_set_long_mode(s_ota_message_label, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_height(s_ota_message_label, 38);
    lv_obj_set_scrollable(s_ota_message_label, false);

    s_ota_check_button = ui_create_button(s_ota_screen, "Check for Updates", 140, 42, 294,
        UI_CARD_COLOR, UI_TEXT_COLOR, &lv_font_montserrat_14, ui_ota_check_clicked);
    lv_obj_align(s_ota_check_button, LV_ALIGN_TOP_MID, -73, 294);
    ui_add_border(s_ota_check_button, UI_BORDER_COLOR);
    s_ota_start_button = ui_create_button(s_ota_screen, "Install Update", 140, 42, 294,
        UI_PRIMARY_COLOR, UI_BG_COLOR, &lv_font_montserrat_14, ui_ota_start_clicked);
    lv_obj_align(s_ota_start_button, LV_ALIGN_TOP_MID, 73, 294);
    s_ota_back_button = ui_create_button(s_ota_screen, LV_SYMBOL_LEFT " Back", 120, 42, 344,
        UI_CARD_COLOR, UI_TEXT_COLOR, &lv_font_montserrat_20, ui_ota_back_clicked);
    ui_add_border(s_ota_back_button, UI_BORDER_COLOR);
    ui_ota_apply_controls();
}

void ui_show_ota(void)
{
    ui_clear_wifi_password();
    if (s_ota_screen == NULL) ui_build_ota_screen();
    if (s_ota_screen == NULL) return;
    s_ota_message_override = false;
    lv_screen_load(s_ota_screen);
    ESP_LOGI(TAG, "GitHub OTA screen opened");
}

void ui_set_ota_message(const char *message, bool is_error)
{
    if (s_ota_message_label == NULL) return;
    s_ota_message_override = message != NULL && message[0] != '\0';
    ui_update_label(s_ota_message_label, message ? message : "");
    ui_update_label_color(s_ota_message_label, is_error ? UI_MAX_COLOR : UI_MUTED_COLOR);
}

void ui_set_ota_status(const ui_ota_status_t *status)
{
    if (status == NULL || s_ota_screen == NULL) return;
    s_ota_connected = status->wifi_connected;
    s_ota_busy = status->running || status->completed || status->state == UI_OTA_STATE_SUCCESS;
    s_ota_available = status->update_available && status->state == UI_OTA_STATE_UPDATE_AVAILABLE;
    ui_ota_apply_controls();
    ui_update_label(s_ota_network_label,
        s_ota_connected ? "Wi-Fi connected" : "Connect to Wi-Fi first");
    ui_update_label_color(s_ota_network_label,
        s_ota_connected ? UI_SUCCESS_COLOR : UI_MAX_COLOR);

    char text[96];
    snprintf(text, sizeof(text), "Installed: %.31s",
        status->current_version[0] ? status->current_version : "--");
    ui_update_label(s_ota_current_label, text);
    snprintf(text, sizeof(text), "Latest: %.31s",
        status->latest_version[0] ? status->latest_version :
        status->state == UI_OTA_STATE_CHECKING ? "Checking..." : "Not checked");
    ui_update_label(s_ota_latest_label, text);
    ui_update_label_color(s_ota_latest_label, s_ota_available ? UI_SUCCESS_COLOR : UI_MUTED_COLOR);

    bool transfer = status->state == UI_OTA_STATE_CONNECTING ||
        status->state == UI_OTA_STATE_DOWNLOADING ||
        status->state == UI_OTA_STATE_VERIFYING || status->state == UI_OTA_STATE_SUCCESS;
    lv_obj_set_hidden(s_ota_notes_label, transfer);
    lv_obj_set_hidden(s_ota_progress_label, !transfer);
    lv_obj_set_hidden(s_ota_progress_track, !transfer);
    lv_obj_set_hidden(s_ota_bytes_label, !transfer);
    if (!transfer) {
        /* Bounded preview; the complete notes remain in service metadata. */
        ui_update_label(s_ota_notes_label, s_ota_available && status->release_notes[0]
            ? status->release_notes : "");
    }

    unsigned progress = status->completed || status->state == UI_OTA_STATE_SUCCESS
        ? 100U : (unsigned)status->progress;
    if (progress > 100U) progress = 100U;
    if (!status->completed && status->state != UI_OTA_STATE_SUCCESS && progress > 99U) progress = 99U;
    snprintf(text, sizeof(text), "%u%%", progress);
    ui_update_label(s_ota_progress_label, text);
    uint32_t color = status->failed ? UI_MAX_COLOR :
        status->completed ? UI_SUCCESS_COLOR : UI_PRIMARY_COLOR;
    ui_update_label_color(s_ota_progress_label, color);
    unsigned width = (260U * progress) / 100U;
    lv_obj_set_hidden(s_ota_progress_fill, !transfer || width == 0);
    if (width > 0) lv_obj_set_width(s_ota_progress_fill, (int32_t)width);
    if (!lv_color_eq(lv_obj_get_style_bg_color(s_ota_progress_fill, 0), lv_color_hex(color))) {
        lv_obj_set_style_bg_color(s_ota_progress_fill, lv_color_hex(color), 0);
    }
    long downloaded = status->bytes_downloaded > 0 ? (long)status->bytes_downloaded : 0L;
    if (status->total_bytes > 0) {
        snprintf(text, sizeof(text), "%ld / %ld KiB", downloaded / 1024L,
            (long)status->total_bytes / 1024L);
    } else {
        snprintf(text, sizeof(text), "%ld KiB downloaded", downloaded / 1024L);
    }
    ui_update_label(s_ota_bytes_label, text);

    if (s_ota_busy) s_ota_message_override = false;
    if (!s_ota_message_override) {
        const char *message = status->message;
        if (message == NULL || message[0] == '\0') {
            switch (status->state) {
                case UI_OTA_STATE_CHECKING: message = "Checking GitHub..."; break;
                case UI_OTA_STATE_UP_TO_DATE: message = "No update available"; break;
                case UI_OTA_STATE_UPDATE_AVAILABLE: message = "New firmware available"; break;
                case UI_OTA_STATE_CONNECTING: message = "Connecting..."; break;
                case UI_OTA_STATE_DOWNLOADING: message = "Downloading firmware..."; break;
                case UI_OTA_STATE_VERIFYING: message = "Verifying firmware..."; break;
                case UI_OTA_STATE_SUCCESS: message = "Restarting..."; break;
                case UI_OTA_STATE_FAILED: message = "Failed. Check again."; break;
                default: message = s_ota_connected ? "Check for updates" : "Connect to Wi-Fi first"; break;
            }
        }
        if (transfer && s_ota_busy && !status->completed && status->state != UI_OTA_STATE_SUCCESS) {
            snprintf(text, sizeof(text), "%.40s\nDo not power off", message);
            ui_update_label(s_ota_message_label, text);
        } else {
            ui_update_label(s_ota_message_label, message);
        }
        ui_update_label_color(s_ota_message_label,
            status->failed || status->state == UI_OTA_STATE_FAILED ? UI_MAX_COLOR :
            status->completed || s_ota_available || status->state == UI_OTA_STATE_UP_TO_DATE ? UI_SUCCESS_COLOR :
            s_ota_busy ? UI_BMP_COLOR : UI_MUTED_COLOR);
    }
}

/* =====================================================
 * PUBLIC UI INITIALIZATION
 * ===================================================== */

esp_err_t ui_init(void)
{
    ESP_LOGI(TAG, "Creating NEXUS smartwatch UI");

    ui_build_home_screen();

    ui_build_menu_screen();

    ui_build_menu_page_2();

    ui_build_qmi_screen();

    ui_build_bmp_screen();

    ui_build_max_screen();

    ui_build_bluetooth_screen();

    ui_build_wifi_screen();

    ui_build_wifi_scan_screen();

    /* Password and OTA screens are created on first use. */

    lv_screen_load(s_home_screen);

    ESP_LOGI(TAG, "Nine screens created; password and OTA screens deferred");

    ESP_LOGI(TAG, "QMI dashboard initialized");
    ESP_LOGI(TAG, "BMP dashboard initialized");
    ESP_LOGI(TAG, "MAX dashboard initialized");
    ESP_LOGI(TAG, "Bluetooth dashboard initialized");
    ESP_LOGI(TAG, "Wi-Fi dashboard initialized");

    ESP_LOGI(TAG, "NEXUS UI initialized successfully");

    return ESP_OK;
}

/* =====================================================
 * REGISTER APPLICATION CALLBACK
 * ===================================================== */

void ui_register_event_callback(
    ui_event_callback_t callback,
    void *user_data)
{
    s_event_callback = callback;
    s_event_user_data = user_data;
}

/* =====================================================
 * PUBLIC SCREEN NAVIGATION
 * ===================================================== */

void ui_show_home(void)
{
    ui_clear_wifi_password();

    if (s_home_screen != NULL) {
        lv_screen_load(s_home_screen);
    }
}

void ui_show_menu(void)
{
    ui_clear_wifi_password();

    if (s_menu_screen != NULL) {
        lv_screen_load(s_menu_screen);
    }
}

void ui_show_menu_page_2(void)
{
    ui_clear_wifi_password();

    if (s_menu_page_2 != NULL) {
        lv_screen_load(s_menu_page_2);
    }
}

void ui_show_qmi(void)
{
    ui_clear_wifi_password();

    if (s_qmi_screen != NULL) {
        lv_screen_load(s_qmi_screen);
    }
}

void ui_show_bmp(void)
{
    ui_clear_wifi_password();

    if (s_bmp_screen != NULL) {
        lv_screen_load(s_bmp_screen);
    }
}

void ui_show_max(void)
{
    ui_clear_wifi_password();

    if (s_max_screen != NULL) {
        lv_screen_load(s_max_screen);
    }
}

void ui_show_bluetooth(void)
{
    ui_clear_wifi_password();

    if (s_bluetooth_screen != NULL) {
        lv_screen_load(s_bluetooth_screen);
    }
}

void ui_show_wifi(void)
{
    ui_clear_wifi_password();

    s_wifi_message_active = false;

    if (s_wifi_screen != NULL) {
        lv_screen_load(s_wifi_screen);
    }
}

void ui_show_wifi_scan(void)
{
    ui_clear_wifi_password();

    s_wifi_message_active = false;
    s_network_selected = false;

    if (s_wifi_scan_screen != NULL) {
        lv_screen_load(s_wifi_scan_screen);
    }
}

void ui_show_wifi_password(const char *ssid)
{
    if (ssid == NULL) return;
    if (s_wifi_password_screen == NULL) {
        ui_build_wifi_password_screen();
    }
    if (s_wifi_password_screen == NULL) return;

    ui_update_label(
        s_wifi_password_ssid,
        ssid
    );

    ui_clear_wifi_password();

    ui_update_label(
        s_wifi_password_message,
        ""
    );

    lv_keyboard_set_textarea(
        s_wifi_keyboard,
        s_wifi_password_input
    );

    lv_keyboard_set_mode(
        s_wifi_keyboard,
        LV_KEYBOARD_MODE_TEXT_LOWER
    );

    lv_screen_load(
        s_wifi_password_screen
    );
}

/* =====================================================
 * UPDATE INDIVIDUAL QMI VALUE
 * ===================================================== */

static void ui_update_motion_value(
    lv_obj_t *label,
    bool available,
    float value)
{
    if (label == NULL) {
        return;
    }

    if (!available || !isfinite(value)) {

        ui_update_label_font(
            label,
            &lv_font_montserrat_24
        );

        ui_update_label(label, "--");

        return;
    }

    char text[32];

    int length = snprintf(
        text,
        sizeof(text),
        "%.2f",
        (double)value
    );

    if (length < 0 ||
        length >= (int)sizeof(text)) {

        ui_update_label(label, "--");

        return;
    }

    const lv_font_t *font =
        &lv_font_montserrat_24;

    if (length > 5) {
        font = &lv_font_montserrat_18;
    }

    if (length > 7) {
        font = &lv_font_montserrat_14;
    }

    if (length > 10) {

        snprintf(
            text,
            sizeof(text),
            "%.2e",
            (double)value
        );

        font = &lv_font_montserrat_14;
    }

    ui_update_label_font(label, font);
    ui_update_label(label, text);
}

/* =====================================================
 * PUBLIC QMI8658 UPDATE
 * ===================================================== */

void ui_set_qmi_values(
    bool available,
    float ax,
    float ay,
    float az,
    float gx,
    float gy,
    float gz)
{
    if (s_qmi_status_label == NULL) {
        return;
    }

    ui_update_label(
        s_qmi_status_label,
        available
            ? "QMI8658 - Active"
            : "QMI8658 - Unavailable"
    );

    ui_update_label_color(
        s_qmi_status_label,
        available
            ? UI_SUCCESS_COLOR
            : UI_MAX_COLOR
    );

    ui_update_motion_value(
        s_accel_labels[0],
        available,
        ax
    );

    ui_update_motion_value(
        s_accel_labels[1],
        available,
        ay
    );

    ui_update_motion_value(
        s_accel_labels[2],
        available,
        az
    );

    ui_update_motion_value(
        s_gyro_labels[0],
        available,
        gx
    );

    ui_update_motion_value(
        s_gyro_labels[1],
        available,
        gy
    );

    ui_update_motion_value(
        s_gyro_labels[2],
        available,
        gz
    );
}

/* =====================================================
 * BMP280 NUMERICAL UPDATE
 * ===================================================== */

static void ui_update_bmp_number(
    lv_obj_t *label,
    bool available,
    float value,
    const lv_font_t *default_font)
{
    if (label == NULL) {
        return;
    }

    const lv_font_t *font = default_font;

    char text[32];

    uint32_t color = UI_TEXT_COLOR;

    if (!available || !isfinite(value)) {

        snprintf(text, sizeof(text), "--");

        color = UI_MUTED_COLOR;

    } else {

        int length = snprintf(
            text,
            sizeof(text),
            "%.2f",
            (double)value
        );

        if (length < 0 ||
            length >= (int)sizeof(text)) {

            snprintf(text, sizeof(text), "--");

            color = UI_MUTED_COLOR;

        } else {

            if (default_font ==
                    &lv_font_montserrat_48 &&
                length > 6) {

                font = &lv_font_montserrat_36;
            }

            if (length > 8) {

                font = &lv_font_montserrat_24;
            }

            if (length > 10) {

                snprintf(
                    text,
                    sizeof(text),
                    "%.2e",
                    (double)value
                );

                font = &lv_font_montserrat_24;
            }
        }
    }

    ui_update_label_font(label, font);
    ui_update_label_color(label, color);
    ui_update_label(label, text);
}

/* =====================================================
 * PUBLIC BMP280 UPDATE
 * ===================================================== */

void ui_set_bmp_values(
    bool available,
    float temperature_c,
    float pressure_hpa)
{
    if (s_bmp_status_label == NULL) {
        return;
    }

    available = available &&
                isfinite(temperature_c) &&
                isfinite(pressure_hpa) &&
                pressure_hpa > 0.0f;

    ui_update_label(
        s_bmp_status_label,
        available
            ? "BMP280 - Active"
            : "BMP280 - Unavailable"
    );

    ui_update_label_color(
        s_bmp_status_label,
        available
            ? UI_SUCCESS_COLOR
            : UI_MAX_COLOR
    );

    ui_update_label(
        s_bmp_hint_label,
        available
            ? "Ambient temperature"
            : "No sensor data"
    );

    ui_update_bmp_number(
        s_bmp_temperature_label,
        available,
        temperature_c,
        &lv_font_montserrat_48
    );

    ui_update_bmp_number(
        s_bmp_pressure_label,
        available,
        pressure_hpa,
        &lv_font_montserrat_36
    );
}

/* =====================================================
 * MAX30100 NUMERICAL UPDATE
 * ===================================================== */

static void ui_update_max_number(
    lv_obj_t *label,
    bool available,
    uint32_t value)
{
    if (label == NULL) {
        return;
    }

    char text[24];

    const lv_font_t *font =
        &lv_font_montserrat_40;

    uint32_t color = UI_TEXT_COLOR;

    if (!available) {

        snprintf(text, sizeof(text), "--");

        color = UI_MUTED_COLOR;

    } else {

        int length = snprintf(
            text,
            sizeof(text),
            "%lu",
            (unsigned long)value
        );

        if (length < 0 ||
            length >= (int)sizeof(text)) {

            snprintf(text, sizeof(text), "--");

            color = UI_MUTED_COLOR;

        } else {

            if (length > 8) {

                font = &lv_font_montserrat_28;

            } else if (length > 6) {

                font = &lv_font_montserrat_32;
            }
        }
    }

    ui_update_label_font(label, font);
    ui_update_label_color(label, color);
    ui_update_label(label, text);
}

/* =====================================================
 * PUBLIC MAX30100 UPDATE
 * ===================================================== */

void ui_set_max_values(
    bool available,
    uint32_t red,
    uint32_t ir)
{
    if (s_max_status_label == NULL) {
        return;
    }

    ui_update_label(
        s_max_status_label,
        available
            ? "MAX30100 - Active"
            : "MAX30100 - Unavailable"
    );

    ui_update_label_color(
        s_max_status_label,
        available
            ? UI_SUCCESS_COLOR
            : UI_MAX_COLOR
    );

    ui_update_label(
        s_max_red_hint,
        available
            ? "Raw optical reading"
            : "No sensor data"
    );

    ui_update_label(
        s_max_ir_hint,
        available
            ? "Raw optical reading"
            : "No sensor data"
    );

    ui_update_max_number(
        s_max_red_label,
        available,
        red
    );

    ui_update_max_number(
        s_max_ir_label,
        available,
        ir
    );
}

/* =====================================================
 * PUBLIC BLUETOOTH STATUS UPDATE
 * ===================================================== */

void ui_set_bluetooth_status(
    bool available,
    bool enabled,
    bool advertising,
    bool connected,
    bool notifying,
    uint32_t notify_mask)
{
    if (s_ble_switch == NULL ||
        s_ble_status_label == NULL ||
        s_ble_data_label == NULL ||
        s_ble_logo == NULL) {

        return;
    }

    s_ble_updating = true;

    bool switch_checked = lv_obj_has_state(
        s_ble_switch,
        LV_STATE_CHECKED
    );

    if (enabled != switch_checked) {

        if (enabled) {

            lv_obj_add_state(
                s_ble_switch,
                LV_STATE_CHECKED
            );

        } else {

            lv_obj_remove_state(
                s_ble_switch,
                LV_STATE_CHECKED
            );
        }
    }

    bool switch_disabled = lv_obj_has_state(
        s_ble_switch,
        LV_STATE_DISABLED
    );

    if (available && switch_disabled) {

        lv_obj_remove_state(
            s_ble_switch,
            LV_STATE_DISABLED
        );

    } else if (!available && !switch_disabled) {

        lv_obj_add_state(
            s_ble_switch,
            LV_STATE_DISABLED
        );
    }

    s_ble_updating = false;

    const char *status_text;

    uint32_t status_color = UI_MUTED_COLOR;

    if (!available) {

        status_text = "BLE not ready";

    } else if (!enabled) {

        status_text = connected || advertising
            ? "Turning off..."
            : "Bluetooth OFF";

    } else if (connected) {

        status_text = "Connected";
        status_color = UI_SUCCESS_COLOR;

    } else if (advertising) {

        status_text = "Advertising";
        status_color = UI_BLE_COLOR;

    } else {

        status_text = "Starting Bluetooth...";
        status_color = UI_BLE_COLOR;
    }

    ui_update_label(
        s_ble_status_label,
        status_text
    );

    ui_update_label_color(
        s_ble_status_label,
        status_color
    );

    lv_color_t logo_color =
        lv_color_hex(status_color);

    if (!lv_color_eq(
            lv_obj_get_style_border_color(
                s_ble_logo,
                0
            ),
            logo_color)) {

        lv_obj_set_style_border_color(
            s_ble_logo,
            logo_color,
            0
        );
    }

    char data_text[64];

    uint32_t data_color = UI_MUTED_COLOR;

    if (!available) {

        snprintf(
            data_text,
            sizeof(data_text),
            "Waiting for BLE"
        );

    } else if (!enabled) {

        snprintf(
            data_text,
            sizeof(data_text),
            "Notifications disabled"
        );

    } else if (!connected) {

        snprintf(
            data_text,
            sizeof(data_text),
            "Waiting for mobile"
        );

    } else if (!notifying) {

        snprintf(
            data_text,
            sizeof(data_text),
            "No subscriptions"
        );

    } else {

        unsigned int count = 0;

        for (unsigned int i = 0; i < 6; i++) {

            if (notify_mask & (1U << i)) {
                count++;
            }
        }

        snprintf(
            data_text,
            sizeof(data_text),
            "%u/6 axes subscribed",
            count
        );

        data_color = UI_SUCCESS_COLOR;
    }

    ui_update_label(
        s_ble_data_label,
        data_text
    );

    ui_update_label_color(
        s_ble_data_label,
        data_color
    );
}

/* =====================================================
 * WIFI TEMPORARY MESSAGE CHECK
 * ===================================================== */

static bool ui_wifi_message_pending(void)
{
    if (!s_wifi_message_active) {
        return false;
    }

    if (lv_tick_elaps(s_wifi_message_tick) >=
        UI_WIFI_MESSAGE_DURATION_MS) {

        s_wifi_message_active = false;

        return false;
    }

    return true;
}

/* =====================================================
 * CLEAR WIFI NETWORK LIST
 * ===================================================== */

static void ui_clear_wifi_network_list(void)
{
    memset(s_wifi_networks, 0, sizeof(s_wifi_networks));
    s_wifi_network_count = 0;
    s_wifi_list_valid = false;
    s_network_selected = false;
    s_wifi_page = 0;
    ui_render_wifi_page();
}

/* =====================================================
 * PUBLIC WIFI STATUS UPDATE
 * ===================================================== */

void ui_set_wifi_status(
    const ui_wifi_status_t *status)
{
    if (status == NULL ||
        s_wifi_switch == NULL) {

        return;
    }

    s_wifi_enabled =
        status->available && status->enabled;

    s_wifi_scanning = status->scanning;

    /* Synchronize Wi-Fi switch */

    s_wifi_updating = true;

    bool checked = lv_obj_has_state(
        s_wifi_switch,
        LV_STATE_CHECKED
    );

    if (checked != status->enabled) {

        if (status->enabled) {

            lv_obj_add_state(
                s_wifi_switch,
                LV_STATE_CHECKED
            );

        } else {

            lv_obj_remove_state(
                s_wifi_switch,
                LV_STATE_CHECKED
            );
        }
    }

    bool disabled = lv_obj_has_state(
        s_wifi_switch,
        LV_STATE_DISABLED
    );

    if (status->available && disabled) {

        lv_obj_remove_state(
            s_wifi_switch,
            LV_STATE_DISABLED
        );

    } else if (!status->available && !disabled) {

        lv_obj_add_state(
            s_wifi_switch,
            LV_STATE_DISABLED
        );
    }

    s_wifi_updating = false;

    /* Connection status */

    const char *state_text = "Unknown";

    uint32_t state_color = UI_MUTED_COLOR;

    if (!status->available) {

        state_text = "Wi-Fi not ready";

    } else {

        switch (status->state) {

            case UI_WIFI_STATE_OFF:

                state_text = "Wi-Fi OFF";
                break;

            case UI_WIFI_STATE_IDLE:

                state_text = "Not connected";
                break;

            case UI_WIFI_STATE_SCANNING:

                state_text = "Scanning...";
                state_color = UI_BMP_COLOR;
                break;

            case UI_WIFI_STATE_CONNECTING:

                state_text = "Connecting...";
                state_color = UI_BMP_COLOR;
                break;

            case UI_WIFI_STATE_CONNECTED:

                state_text = "Connected";
                state_color = UI_WIFI_COLOR;
                break;

            case UI_WIFI_STATE_DISCONNECTED:

                state_text = "Disconnected";
                state_color = UI_MAX_COLOR;
                break;

            case UI_WIFI_STATE_ERROR:

                state_text = "Connection error";
                state_color = UI_MAX_COLOR;
                break;

            default:
                break;
        }
    }

    bool message_pending =
        ui_wifi_message_pending();

    if (!message_pending ||
        lv_screen_active() != s_wifi_screen) {

        ui_update_label(
            s_wifi_status_label,
            state_text
        );

        ui_update_label_color(
            s_wifi_status_label,
            state_color
        );
    }

    /* Network information */

    char text[96];

    snprintf(
        text,
        sizeof(text),
        "Network: %.*s",
        UI_WIFI_SSID_SIZE - 1,
        status->enabled && status->ssid[0]
            ? status->ssid
            : "--"
    );

    ui_update_label(
        s_wifi_ssid_label,
        text
    );

    snprintf(
        text,
        sizeof(text),
        "IP: %.15s",
        status->connected &&
        status->ip_address[0]
            ? status->ip_address
            : "--"
    );

    ui_update_label(
        s_wifi_ip_label,
        text
    );

    if (status->connected) {

        snprintf(
            text,
            sizeof(text),
            "Signal: %d dBm | CH %u",
            (int)status->rssi,
            (unsigned int)status->channel
        );

    } else {

        snprintf(
            text,
            sizeof(text),
            "Signal: --"
        );
    }

    ui_update_label(
        s_wifi_rssi_label,
        text
    );

    /* Internet connectivity */

    const char *internet_text =
        "Internet: Unknown";

    uint32_t internet_color =
        UI_MUTED_COLOR;

    if (status->connected) {

        switch (status->internet_state) {

            case UI_WIFI_INTERNET_CHECKING:

                internet_text =
                    "Internet: Checking...";

                internet_color =
                    UI_BMP_COLOR;

                break;

            case UI_WIFI_INTERNET_AVAILABLE:

                internet_text =
                    "Internet: Available";

                internet_color =
                    UI_WIFI_COLOR;

                break;

            case UI_WIFI_INTERNET_UNAVAILABLE:

                internet_text =
                    "Internet: Not verified";

                internet_color =
                    UI_MAX_COLOR;

                break;

            default:
                break;
        }
    }

    ui_update_label(
        s_wifi_internet_label,
        internet_text
    );

    ui_update_label_color(
        s_wifi_internet_label,
        internet_color
    );

    /* Connection management buttons */

    bool ready =
        status->available &&
        status->enabled;

    bool connecting =
        status->state ==
        UI_WIFI_STATE_CONNECTING;

    bool busy =
        connecting ||
        status->scanning;

    ui_set_button_enabled(
        s_wifi_scan_button,
        ready && !busy
    );

    ui_set_button_enabled(
        s_wifi_disconnect_button,
        ready &&
        (status->connected || connecting)
    );

    ui_set_button_enabled(
        s_wifi_reconnect_button,
        ready &&
        !busy &&
        !status->connected &&
        status->credentials_saved
    );

    ui_set_button_enabled(
        s_wifi_forget_button,
        ready &&
        !busy &&
        status->credentials_saved
    );

    ui_set_button_enabled(
        s_wifi_check_button,
        ready &&
        status->connected &&
        status->internet_state !=
            UI_WIFI_INTERNET_CHECKING
    );

    ui_set_button_enabled(
        s_wifi_rescan_button,
        ready && !busy
    );

    /* Clear stale network list */

    if (!ready || status->scanning) {

        if (s_wifi_list_valid) {

            ui_clear_wifi_network_list();
        }
    }

    /* Scan screen status */

    if (message_pending &&
        lv_screen_active() == s_wifi_scan_screen) {

        return;
    }

    if (!ready) {

        ui_update_label(
            s_wifi_scan_status,
            "Wi-Fi disabled"
        );

        ui_update_label_color(
            s_wifi_scan_status,
            UI_MUTED_COLOR
        );

    } else if (status->scanning) {

        ui_update_label(
            s_wifi_scan_status,
            "Scanning networks..."
        );

        ui_update_label_color(
            s_wifi_scan_status,
            UI_BMP_COLOR
        );

    } else if (status->scan_complete) {

        snprintf(
            text,
            sizeof(text),
            "%u networks found",
            (unsigned int)status->network_count
        );

        ui_update_label(
            s_wifi_scan_status,
            text
        );

        ui_update_label_color(
            s_wifi_scan_status,
            UI_WIFI_COLOR
        );

    } else {

        ui_update_label(
            s_wifi_scan_status,
            "Scan nearby Wi-Fi"
        );

        ui_update_label_color(
            s_wifi_scan_status,
            UI_MUTED_COLOR
        );
    }
}

/* =====================================================
 * COMPARE WIFI NETWORK LIST
 * ===================================================== */

static bool ui_wifi_networks_equal(
    const ui_wifi_network_t *networks,
    size_t count)
{
    if (!s_wifi_list_valid ||
        count != s_wifi_network_count) {

        return false;
    }

    for (size_t i = 0; i < count; i++) {

        const ui_wifi_network_t *a =
            &networks[i];

        const ui_wifi_network_t *b =
            &s_wifi_networks[i];

        if (strncmp(
                a->ssid,
                b->ssid,
                UI_WIFI_SSID_SIZE - 1
            ) != 0 ||

            a->rssi != b->rssi ||

            a->channel != b->channel ||

            a->password_required !=
                b->password_required ||

            a->supported != b->supported) {

            return false;
        }
    }

    return true;
}

/* =====================================================
 * PUBLIC WIFI NETWORK LIST UPDATE
 * ===================================================== */

void ui_set_wifi_networks(const ui_wifi_network_t *networks, size_t network_count)
{
    if (s_wifi_network_list == NULL) return;
    /* Explicit clear must work even while scanning or disabled. */
    if (networks == NULL) {
        if (network_count == 0) ui_clear_wifi_network_list();
        return;
    }
    if (!s_wifi_enabled || s_wifi_scanning) return;
    if (network_count > UI_WIFI_MAX_NETWORKS) network_count = UI_WIFI_MAX_NETWORKS;
    if (ui_wifi_networks_equal(networks, network_count)) return;
    ui_clear_wifi_network_list();
    s_wifi_network_count = network_count;
    if (network_count > 0) {
        memcpy(s_wifi_networks, networks, network_count * sizeof(s_wifi_networks[0]));
    }
    for (size_t i = 0; i < network_count; ++i) {
        s_wifi_networks[i].ssid[UI_WIFI_SSID_SIZE - 1] = '\0';
    }
    s_wifi_list_valid = true;
    ui_render_wifi_page();
    ESP_LOGI(TAG, "Wi-Fi list: %u networks, %u reusable rows", (unsigned)network_count, (unsigned)UI_WIFI_ROWS);
}

/* =====================================================
 * PUBLIC GET SELECTED WIFI NETWORK
 * ===================================================== */

esp_err_t ui_get_selected_wifi_network(
    ui_wifi_network_t *network)
{
    if (network == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_network_selected) {
        return ESP_ERR_INVALID_STATE;
    }

    *network = s_selected_network;

    return ESP_OK;
}

/* =====================================================
 * PUBLIC GET WIFI PASSWORD
 * ===================================================== */

esp_err_t ui_get_wifi_password(
    char *password,
    size_t password_size)
{
    if (password == NULL ||
        password_size == 0) {

        return ESP_ERR_INVALID_ARG;
    }

    password[0] = '\0';

    if (s_wifi_password_input == NULL) {

        return ESP_ERR_INVALID_STATE;
    }

    const char *text = lv_textarea_get_text(
        s_wifi_password_input
    );

    if (text == NULL) {

        return ESP_ERR_INVALID_STATE;
    }

    size_t length = strlen(text);

    if (length >= password_size ||
        length >= UI_WIFI_PASSWORD_SIZE) {

        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(
        password,
        text,
        length + 1
    );

    return ESP_OK;
}

/* =====================================================
 * PUBLIC CLEAR WIFI PASSWORD
 * ===================================================== */

void ui_clear_wifi_password(void)
{
    if (s_wifi_password_input != NULL) {

        const char *text = lv_textarea_get_text(
            s_wifi_password_input
        );

        if (text != NULL && text[0] != '\0') {

            lv_textarea_set_text(
                s_wifi_password_input,
                ""
            );
        }
    }
}

/* =====================================================
 * PUBLIC WIFI MESSAGE
 * ===================================================== */

void ui_set_wifi_message(
    const char *message,
    bool is_error)
{
    if (message == NULL) {
        message = "";
    }

    uint32_t color =
        is_error
            ? UI_MAX_COLOR
            : UI_WIFI_COLOR;

    lv_obj_t *screen = lv_screen_active();

    if (screen == s_wifi_password_screen) {

        ui_update_label(
            s_wifi_password_message,
            message
        );

        ui_update_label_color(
            s_wifi_password_message,
            color
        );

    } else if (screen == s_wifi_scan_screen) {

        ui_update_label(
            s_wifi_scan_status,
            message
        );

        ui_update_label_color(
            s_wifi_scan_status,
            color
        );

        s_wifi_message_tick = lv_tick_get();

        s_wifi_message_active =
            message[0] != '\0';

    } else {

        ui_update_label(
            s_wifi_status_label,
            message
        );

        ui_update_label_color(
            s_wifi_status_label,
            color
        );

        s_wifi_message_tick = lv_tick_get();

        s_wifi_message_active =
            message[0] != '\0';
    }
}

/* =====================================================
 * LEGACY QMI TEXT INTERFACE
 * ===================================================== */

void ui_set_qmi_text(const char *text)
{
    if (text == NULL) {
        return;
    }

    float ax, ay, az;
    float gx, gy, gz;

    int count = sscanf(
        text,
        "ACCELEROMETER\n"
        "X: %f\n"
        "Y: %f\n"
        "Z: %f\n"
        "GYROSCOPE\n"
        "X: %f\n"
        "Y: %f\n"
        "Z: %f",
        &ax,
        &ay,
        &az,
        &gx,
        &gy,
        &gz
    );

    if (count == 6) {

        ui_set_qmi_values(
            true,
            ax, ay, az,
            gx, gy, gz
        );

    } else {

        ui_set_qmi_values(
            false,
            0, 0, 0,
            0, 0, 0
        );
    }
}

/* =====================================================
 * LEGACY BMP TEXT INTERFACE
 * ===================================================== */

void ui_set_bmp_text(const char *text)
{
    if (text == NULL) {
        return;
    }

    float temperature;
    float pressure;

    int count = sscanf(
        text,
        "TEMPERATURE\n"
        "%f C\n"
        "PRESSURE\n"
        "%f hPa",
        &temperature,
        &pressure
    );

    if (count == 2) {

        ui_set_bmp_values(
            true,
            temperature,
            pressure
        );

    } else {

        ui_set_bmp_values(
            false,
            0.0f,
            0.0f
        );
    }
}

/* =====================================================
 * LEGACY MAX TEXT INTERFACE
 * ===================================================== */

void ui_set_max_text(const char *text)
{
    if (text == NULL) {
        return;
    }

    unsigned long red = 0;
    unsigned long ir = 0;

    int count = sscanf(
        text,
        "OPTICAL SENSOR\n"
        "RED: %lu\n"
        "IR: %lu",
        &red,
        &ir
    );

    if (count == 2) {

        ui_set_max_values(
            true,
            (uint32_t)red,
            (uint32_t)ir
        );

    } else {

        ui_set_max_values(
            false,
            0,
            0
        );
    }
}

/* =====================================================
 * BACKWARD COMPATIBILITY
 * ===================================================== */

void ui_set_sensor_text(const char *text)
{
    ui_set_qmi_text(text);
}

/* =====================================================
 * END OF UI.C
 * ===================================================== */
