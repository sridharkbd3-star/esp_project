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

static const char *TAG = "UI";

/* Screen objects */

static lv_obj_t *s_home_screen = NULL;
static lv_obj_t *s_menu_screen = NULL;
static lv_obj_t *s_qmi_screen = NULL;
static lv_obj_t *s_bmp_screen = NULL;
static lv_obj_t *s_max_screen = NULL;
static lv_obj_t *s_bluetooth_screen = NULL;

/* QMI8658 labels */

static lv_obj_t *s_qmi_status_label = NULL;
static lv_obj_t *s_accel_labels[3] = {NULL};
static lv_obj_t *s_gyro_labels[3] = {NULL};

/* BMP280 labels */

static lv_obj_t *s_bmp_status_label = NULL;
static lv_obj_t *s_bmp_temperature_label = NULL;
static lv_obj_t *s_bmp_pressure_label = NULL;
static lv_obj_t *s_bmp_hint_label = NULL;

/* MAX30100 labels */

static lv_obj_t *s_max_status_label = NULL;
static lv_obj_t *s_max_red_label = NULL;
static lv_obj_t *s_max_ir_label = NULL;
static lv_obj_t *s_max_red_hint = NULL;
static lv_obj_t *s_max_ir_hint = NULL;

/* Application callback */

static ui_event_callback_t s_event_callback = NULL;
static void *s_event_user_data = NULL;

typedef enum {
    UI_ICON_MOTION = 0,
    UI_ICON_TEMPERATURE,
    UI_ICON_OPTICAL,
    UI_ICON_BLUETOOTH
} ui_icon_t;

/* =====================================================
 * UI EVENTS
 * ===================================================== */

static void ui_emit_event(ui_event_t event)
{
    if (s_event_callback != NULL) {
        s_event_callback(event, s_event_user_data);
    }
}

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
    ui_emit_event(UI_EVENT_BACK);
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

    lv_obj_set_style_text_font(
        label,
        font,
        0
    );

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

    lv_obj_set_style_radius(
        panel,
        radius,
        0
    );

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

static void ui_add_border(
    lv_obj_t *obj,
    uint32_t color)
{
    lv_obj_set_style_border_width(
        obj,
        1,
        0
    );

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

    lv_obj_set_size(
        button,
        width,
        height
    );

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

    lv_obj_add_event_cb(
        button,
        callback,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *label = lv_label_create(button);

    lv_label_set_text(label, text);

    lv_obj_set_style_text_font(
        label,
        font,
        0
    );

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
 * BACK BUTTON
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

    ui_add_border(
        button,
        UI_BORDER_COLOR
    );
}

/* =====================================================
 * VECTOR LINE
 * ===================================================== */

static lv_obj_t *ui_draw_line(
    lv_obj_t *parent,
    const lv_point_precise_t *points,
    uint32_t count,
    uint32_t color,
    int width)
{
    lv_obj_t *line = lv_line_create(parent);

    lv_line_set_points(
        line,
        points,
        count
    );

    lv_obj_set_style_line_color(
        line,
        lv_color_hex(color),
        0
    );

    lv_obj_set_style_line_width(
        line,
        width,
        0
    );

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

            ui_draw_line(
                parent, horizontal, 2, color, 3
            );

            ui_draw_line(
                parent, vertical, 2, color, 3
            );

            ui_draw_line(
                parent, diagonal_1, 2, color, 3
            );

            ui_draw_line(
                parent, diagonal_2, 2, color, 3
            );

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
                sizeof(thermometer) /
                    sizeof(thermometer[0]),
                color,
                3
            );

            ui_draw_line(
                parent,
                mercury,
                2,
                color,
                3
            );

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

            ui_draw_line(
                parent,
                bluetooth,
                4,
                color,
                3
            );

            ui_draw_line(
                parent,
                bluetooth_2,
                3,
                color,
                3
            );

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

    ui_add_border(
        tile,
        UI_BORDER_COLOR
    );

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

    ui_draw_icon(
        icon_box,
        icon,
        accent
    );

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

    lv_obj_set_style_border_width(
        ring,
        2,
        0
    );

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

    ui_add_border(
        logo,
        UI_PRIMARY_COLOR
    );

    lv_obj_set_style_border_width(
        logo,
        2,
        0
    );

    static const lv_point_precise_t pulse_points[] = {
        {0, 23}, {14, 23},
        {23, 2}, {37, 45},
        {49, 14}, {58, 23},
        {66, 23}
    };

    lv_obj_t *pulse = ui_draw_line(
        logo,
        pulse_points,
        sizeof(pulse_points) /
            sizeof(pulse_points[0]),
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
 * SCREEN 2: DASHBOARD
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

    ui_create_back_button(
        s_menu_screen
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
        294,
        108,
        59,
        y,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(
        card,
        UI_BORDER_COLOR
    );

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

        /* Corrected QMI alignment */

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
 * SCREEN 3: QMI8658 MOTION DASHBOARD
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

    ui_create_back_button(
        s_qmi_screen
    );
}

/* =====================================================
 * SCREEN 4: BMP280 ENVIRONMENT DASHBOARD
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

    ui_create_back_button(
        s_bmp_screen
    );
}

/* =====================================================
 * MAX30100 OPTICAL CHANNEL CARD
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
        294,
        108,
        59,
        y,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(
        card,
        UI_BORDER_COLOR
    );

    /* Optical channel indicator */

    ui_create_panel(
        card,
        14, 14,
        21, 17,
        LV_RADIUS_CIRCLE,
        accent
    );

    /* Channel heading */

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

    /* Raw numerical reading */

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

    /* Reading description */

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
 * SCREEN 5: MAX30100 OPTICAL DASHBOARD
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

    /* Live sensor availability */

    s_max_status_label = ui_create_label(
        s_max_screen,
        "MAX30100 - Waiting",
        280,
        66,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    /* RED optical channel */

    ui_create_optical_card(
        s_max_screen,
        101,
        "RED CHANNEL",
        UI_MAX_COLOR,
        &s_max_red_label,
        &s_max_red_hint
    );

    /* Infrared optical channel */

    ui_create_optical_card(
        s_max_screen,
        219,
        "INFRARED CHANNEL",
        UI_MAX_IR_COLOR,
        &s_max_ir_label,
        &s_max_ir_hint
    );

    ui_create_back_button(
        s_max_screen
    );
}

/* =====================================================
 * SCREEN 6: BLUETOOTH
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

    lv_obj_t *logo = ui_create_panel(
        s_bluetooth_screen,
        110, 110,
        151, 84,
        LV_RADIUS_CIRCLE,
        0x142A49
    );

    ui_add_border(
        logo,
        UI_BLE_COLOR
    );

    lv_obj_set_style_border_width(
        logo,
        2,
        0
    );

    static const lv_point_precise_t bluetooth_large[] = {
        {35, 2}, {35, 68},
        {59, 48}, {11, 15}
    };

    static const lv_point_precise_t bluetooth_large_2[] = {
        {35, 2}, {59, 22}, {11, 55}
    };

    lv_obj_t *icon_box = lv_obj_create(logo);

    lv_obj_remove_style_all(icon_box);

    lv_obj_set_size(icon_box, 70, 70);

    lv_obj_center(icon_box);

    lv_obj_set_clickable(icon_box, false);
    lv_obj_set_scrollable(icon_box, false);

    ui_draw_line(
        icon_box,
        bluetooth_large,
        4,
        UI_BLE_COLOR,
        5
    );

    ui_draw_line(
        icon_box,
        bluetooth_large_2,
        3,
        UI_BLE_COLOR,
        5
    );

    ui_create_label(
        s_bluetooth_screen,
        "ESP32_SENSOR",
        280,
        205,
        UI_TEXT_COLOR,
        &lv_font_montserrat_22
    );

    lv_obj_t *control_card = ui_create_panel(
        s_bluetooth_screen,
        272, 72,
        70, 248,
        20,
        UI_CARD_COLOR
    );

    ui_add_border(
        control_card,
        UI_BORDER_COLOR
    );

    ui_create_label(
        control_card,
        "Bluetooth control",
        250,
        10,
        UI_BLE_COLOR,
        &lv_font_montserrat_18
    );

    ui_create_label(
        control_card,
        "Integration pending",
        250,
        40,
        UI_MUTED_COLOR,
        &lv_font_montserrat_16
    );

    ui_create_back_button(
        s_bluetooth_screen
    );
}

/* =====================================================
 * PUBLIC UI INITIALIZATION
 * ===================================================== */

esp_err_t ui_init(void)
{
    ESP_LOGI(
        TAG,
        "Creating NEXUS smartwatch UI"
    );

    ui_build_home_screen();

    ui_build_menu_screen();

    ui_build_qmi_screen();

    ui_build_bmp_screen();

    ui_build_max_screen();

    ui_build_bluetooth_screen();

    lv_screen_load(s_home_screen);

    ESP_LOGI(
        TAG,
        "All six screens created"
    );

    ESP_LOGI(
        TAG,
        "QMI motion dashboard initialized"
    );

    ESP_LOGI(
        TAG,
        "BMP environment dashboard initialized"
    );

    ESP_LOGI(
        TAG,
        "MAX optical dashboard initialized"
    );

    ESP_LOGI(
        TAG,
        "NEXUS UI initialized successfully"
    );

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
 * SCREEN NAVIGATION
 * ===================================================== */

void ui_show_home(void)
{
    if (s_home_screen != NULL) {
        lv_screen_load(s_home_screen);
    }
}

void ui_show_menu(void)
{
    if (s_menu_screen != NULL) {
        lv_screen_load(s_menu_screen);
    }
}

void ui_show_qmi(void)
{
    if (s_qmi_screen != NULL) {
        lv_screen_load(s_qmi_screen);
    }
}

void ui_show_bmp(void)
{
    if (s_bmp_screen != NULL) {
        lv_screen_load(s_bmp_screen);
    }
}

void ui_show_max(void)
{
    if (s_max_screen != NULL) {
        lv_screen_load(s_max_screen);
    }
}

void ui_show_bluetooth(void)
{
    if (s_bluetooth_screen != NULL) {
        lv_screen_load(s_bluetooth_screen);
    }
}

/* =====================================================
 * UPDATE LABEL ONLY WHEN TEXT CHANGES
 * ===================================================== */

static void ui_update_label(
    lv_obj_t *label,
    const char *text)
{
    if (label == NULL || text == NULL) {
        return;
    }

    if (strcmp(
            lv_label_get_text(label),
            text
        ) != 0) {

        lv_label_set_text(label, text);
    }
}

/* =====================================================
 * UPDATE LABEL COLOR ONLY WHEN REQUIRED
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
            new_color
        )) {

        lv_obj_set_style_text_color(
            label,
            new_color,
            0
        );
    }
}

/* =====================================================
 * UPDATE LABEL FONT ONLY WHEN REQUIRED
 * ===================================================== */

static void ui_update_label_font(
    lv_obj_t *label,
    const lv_font_t *font)
{
    if (label == NULL || font == NULL) {
        return;
    }

    if (lv_obj_get_style_text_font(
            label,
            0
        ) != font) {

        lv_obj_set_style_text_font(
            label,
            font,
            0
        );
    }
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

    ui_update_label_font(
        label,
        font
    );

    ui_update_label(
        label,
        text
    );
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

    if (available) {

        ui_update_label(
            s_qmi_status_label,
            "QMI8658 - Active"
        );

        ui_update_label_color(
            s_qmi_status_label,
            UI_SUCCESS_COLOR
        );

    } else {

        ui_update_label(
            s_qmi_status_label,
            "QMI8658 - Unavailable"
        );

        ui_update_label_color(
            s_qmi_status_label,
            UI_MAX_COLOR
        );
    }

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

        snprintf(
            text,
            sizeof(text),
            "--"
        );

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

            snprintf(
                text,
                sizeof(text),
                "--"
            );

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

    ui_update_label_font(
        label,
        font
    );

    ui_update_label_color(
        label,
        color
    );

    ui_update_label(
        label,
        text
    );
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

    if (available) {

        ui_update_label(
            s_bmp_status_label,
            "BMP280 - Active"
        );

        ui_update_label_color(
            s_bmp_status_label,
            UI_SUCCESS_COLOR
        );

        ui_update_label(
            s_bmp_hint_label,
            "Ambient temperature"
        );

    } else {

        ui_update_label(
            s_bmp_status_label,
            "BMP280 - Unavailable"
        );

        ui_update_label_color(
            s_bmp_status_label,
            UI_MAX_COLOR
        );

        ui_update_label(
            s_bmp_hint_label,
            "No sensor data"
        );
    }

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
 * MAX30100 INDIVIDUAL NUMERICAL UPDATE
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

        snprintf(
            text,
            sizeof(text),
            "--"
        );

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

            snprintf(
                text,
                sizeof(text),
                "--"
            );

            color = UI_MUTED_COLOR;

        } else {

            /* Prevent long readings from clipping */

            if (length > 8) {

                font = &lv_font_montserrat_28;

            } else if (length > 6) {

                font = &lv_font_montserrat_32;
            }
        }
    }

    ui_update_label_font(
        label,
        font
    );

    ui_update_label_color(
        label,
        color
    );

    ui_update_label(
        label,
        text
    );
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

    if (available) {

        ui_update_label(
            s_max_status_label,
            "MAX30100 - Active"
        );

        ui_update_label_color(
            s_max_status_label,
            UI_SUCCESS_COLOR
        );

        ui_update_label(
            s_max_red_hint,
            "Raw optical reading"
        );

        ui_update_label(
            s_max_ir_hint,
            "Raw optical reading"
        );

    } else {

        ui_update_label(
            s_max_status_label,
            "MAX30100 - Unavailable"
        );

        ui_update_label_color(
            s_max_status_label,
            UI_MAX_COLOR
        );

        ui_update_label(
            s_max_red_hint,
            "No sensor data"
        );

        ui_update_label(
            s_max_ir_hint,
            "No sensor data"
        );
    }

    /* Independent RED channel */

    ui_update_max_number(
        s_max_red_label,
        available,
        red
    );

    /* Independent infrared channel */

    ui_update_max_number(
        s_max_ir_label,
        available,
        ir
    );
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