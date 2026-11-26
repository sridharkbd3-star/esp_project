
#include "ui.h"

#include <stddef.h>

#include "lvgl.h"
#include "esp_log.h"

static const char *TAG = "UI";

/* ---------------------------------------------------------
 * Screen objects
 * --------------------------------------------------------- */

static lv_obj_t *s_home_screen = NULL;
static lv_obj_t *s_menu_screen = NULL;
static lv_obj_t *s_qmi_screen = NULL;
static lv_obj_t *s_bmp_screen = NULL;
static lv_obj_t *s_max_screen = NULL;

/* Sensor value labels */

static lv_obj_t *s_qmi_value_label = NULL;
static lv_obj_t *s_bmp_value_label = NULL;
static lv_obj_t *s_max_value_label = NULL;

/* Application callback */

static ui_event_callback_t s_event_callback = NULL;
static void *s_event_user_data = NULL;

/* ---------------------------------------------------------
 * Colors and dimensions
 * --------------------------------------------------------- */

#define UI_SCREEN_SIZE        412

#define UI_BG_COLOR           0x071426
#define UI_CARD_COLOR         0x14283F
#define UI_PRIMARY_COLOR      0x2277E8
#define UI_TEXT_COLOR         0xFFFFFF
#define UI_MUTED_COLOR        0xB8C9DD

#define UI_BUTTON_WIDTH       145
#define UI_BUTTON_HEIGHT      45

/* ---------------------------------------------------------
 * Emit events to application
 * --------------------------------------------------------- */

static void ui_emit_event(ui_event_t event)
{
    if (s_event_callback != NULL) {
        s_event_callback(
            event,
            s_event_user_data
        );
    }
}

/* ---------------------------------------------------------
 * Button callbacks
 * --------------------------------------------------------- */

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

static void ui_back_clicked(lv_event_t *event)
{
    (void)event;
    ui_emit_event(UI_EVENT_BACK);
}

/* ---------------------------------------------------------
 * Create a screen
 * --------------------------------------------------------- */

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

    lv_obj_set_style_border_width(
        screen,
        0,
        0
    );

    lv_obj_set_style_pad_all(
        screen,
        0,
        0
    );

    lv_obj_clear_flag(
        screen,
        LV_OBJ_FLAG_SCROLLABLE
    );

    return screen;
}

/* ---------------------------------------------------------
 * Create label
 * --------------------------------------------------------- */

static lv_obj_t *ui_create_label(
    lv_obj_t *parent,
    const char *text,
    int width,
    int y,
    uint32_t color)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);

    lv_obj_set_width(label, width);

    lv_obj_set_style_text_font(
        label,
        &lv_font_montserrat_14,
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

    return label;
}

/* ---------------------------------------------------------
 * Create button
 * --------------------------------------------------------- */

static lv_obj_t *ui_create_button(
    lv_obj_t *parent,
    const char *text,
    int width,
    int height,
    int y,
    lv_event_cb_t callback)
{
    lv_obj_t *button = lv_button_create(parent);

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
        16,
        0
    );

    lv_obj_set_style_bg_color(
        button,
        lv_color_hex(UI_PRIMARY_COLOR),
        0
    );

    lv_obj_set_style_border_width(
        button,
        0,
        0
    );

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
        &lv_font_montserrat_14,
        0
    );

    lv_obj_set_style_text_color(
        label,
        lv_color_hex(UI_TEXT_COLOR),
        0
    );

    lv_obj_center(label);

    return button;
}

/* ---------------------------------------------------------
 * Create sensor data card
 * --------------------------------------------------------- */

static lv_obj_t *ui_create_sensor_card(
    lv_obj_t *parent)
{
    lv_obj_t *card = lv_obj_create(parent);

    lv_obj_set_size(
        card,
        290,
        210
    );

    lv_obj_align(
        card,
        LV_ALIGN_TOP_MID,
        0,
        102
    );

    lv_obj_set_style_bg_color(
        card,
        lv_color_hex(UI_CARD_COLOR),
        0
    );

    lv_obj_set_style_bg_opa(
        card,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_radius(
        card,
        20,
        0
    );

    lv_obj_set_style_border_width(
        card,
        0,
        0
    );

    lv_obj_set_style_pad_all(
        card,
        10,
        0
    );

    lv_obj_clear_flag(
        card,
        LV_OBJ_FLAG_SCROLLABLE
    );

    return card;
}

/* ---------------------------------------------------------
 * Create sensor page
 * --------------------------------------------------------- */

static lv_obj_t *ui_create_sensor_page(
    const char *title,
    const char *initial_text,
    lv_obj_t **value_label)
{
    lv_obj_t *screen = ui_create_screen();

    ui_create_label(
        screen,
        title,
        280,
        65,
        UI_TEXT_COLOR
    );

    lv_obj_t *card =
        ui_create_sensor_card(screen);

    *value_label = lv_label_create(card);

    lv_label_set_text(
        *value_label,
        initial_text
    );

    lv_obj_set_width(
        *value_label,
        260
    );

    lv_obj_set_style_text_font(
        *value_label,
        &lv_font_montserrat_14,
        0
    );

    lv_obj_set_style_text_color(
        *value_label,
        lv_color_hex(UI_TEXT_COLOR),
        0
    );

    lv_obj_set_style_text_align(
        *value_label,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_center(*value_label);

    ui_create_button(
        screen,
        "BACK",
        125,
        42,
        326,
        ui_back_clicked
    );

    return screen;
}

/* ---------------------------------------------------------
 * Create home screen
 * --------------------------------------------------------- */

static void ui_build_home_screen(void)
{
    s_home_screen = ui_create_screen();

    ui_create_label(
        s_home_screen,
        "WELCOME",
        260,
        142,
        UI_TEXT_COLOR
    );

    ui_create_button(
        s_home_screen,
        "START",
        UI_BUTTON_WIDTH,
        UI_BUTTON_HEIGHT,
        210,
        ui_start_clicked
    );
}

/* ---------------------------------------------------------
 * Create sensor menu screen
 * --------------------------------------------------------- */

static void ui_build_menu_screen(void)
{
    s_menu_screen = ui_create_screen();

    ui_create_label(
        s_menu_screen,
        "SELECT SENSOR",
        270,
        62,
        UI_TEXT_COLOR
    );

    ui_create_button(
        s_menu_screen,
        "QMI",
        170,
        45,
        110,
        ui_qmi_clicked
    );

    ui_create_button(
        s_menu_screen,
        "BMP",
        170,
        45,
        166,
        ui_bmp_clicked
    );

    ui_create_button(
        s_menu_screen,
        "MAX",
        170,
        45,
        222,
        ui_max_clicked
    );

    ui_create_button(
        s_menu_screen,
        "BACK",
        125,
        42,
        296,
        ui_back_clicked
    );
}

/* ---------------------------------------------------------
 * Public UI initialization
 * --------------------------------------------------------- */

esp_err_t ui_init(void)
{
    ESP_LOGI(TAG, "Creating five LVGL screens");

    ui_build_home_screen();

    ui_build_menu_screen();

    s_qmi_screen = ui_create_sensor_page(
        "QMI8658",
        "Waiting for QMI data...",
        &s_qmi_value_label
    );

    s_bmp_screen = ui_create_sensor_page(
        "BMP280",
        "Waiting for BMP data...",
        &s_bmp_value_label
    );

    s_max_screen = ui_create_sensor_page(
        "MAX30102",
        "Waiting for MAX data...",
        &s_max_value_label
    );

    lv_screen_load(s_home_screen);

    ESP_LOGI(TAG, "UI initialization complete");

    return ESP_OK;
}

/* ---------------------------------------------------------
 * Register event callback
 * --------------------------------------------------------- */

void ui_register_event_callback(
    ui_event_callback_t callback,
    void *user_data)
{
    s_event_callback = callback;
    s_event_user_data = user_data;
}

/* ---------------------------------------------------------
 * Screen navigation functions
 * --------------------------------------------------------- */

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

/* ---------------------------------------------------------
 * Update sensor labels
 * --------------------------------------------------------- */

void ui_set_qmi_text(const char *text)
{
    if (s_qmi_value_label != NULL &&
        text != NULL) {

        lv_label_set_text(
            s_qmi_value_label,
            text
        );
    }
}

void ui_set_bmp_text(const char *text)
{
    if (s_bmp_value_label != NULL &&
        text != NULL) {

        lv_label_set_text(
            s_bmp_value_label,
            text
        );
    }
}

void ui_set_max_text(const char *text)
{
    if (s_max_value_label != NULL &&
        text != NULL) {

        lv_label_set_text(
            s_max_value_label,
            text
        );
    }
}

/* ---------------------------------------------------------
 * Backward compatibility
 * --------------------------------------------------------- */

void ui_set_sensor_text(const char *text)
{
    ui_set_qmi_text(text);
}
