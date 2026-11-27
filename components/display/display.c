#include "display.h"

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "driver/spi_master.h"
#include "driver/gpio.h"

#include "esp_log.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_spd2010.h"
#include "esp_lcd_touch.h"
#include "esp_lcd_touch_spd2010.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "lvgl.h"
#include "board.h"

/* ================= LCD CONFIGURATION ================= */

#define LCD_H_RES             412
#define LCD_V_RES             412
#define LCD_BUFFER_LINES      40

#define LCD_SPI_HOST          SPI2_HOST

#define LCD_QSPI_CLK          BOARD_LCD_CLK
#define LCD_QSPI_D0           BOARD_LCD_D0
#define LCD_QSPI_D1           BOARD_LCD_D1
#define LCD_QSPI_D2           BOARD_LCD_D2
#define LCD_QSPI_D3           BOARD_LCD_D3
#define LCD_QSPI_CS           BOARD_LCD_CS
#define LCD_BACKLIGHT         BOARD_LCD_BL

/* ================= I2C EXPANDER ================= */

#define TCA9554_ADDRESS       0x20
#define TCA_REG_OUTPUT        0x01
#define TCA_REG_CONFIG        0x03

#define TCA_TOUCH_RESET_BIT   (1U << 1)
#define TCA_LCD_RESET_BIT     (1U << 2)

static const char *TAG = "DISPLAY";

/* ================= HARDWARE HANDLES ================= */

static i2c_master_bus_handle_t display_i2c_bus = NULL;
static i2c_master_dev_handle_t tca_dev = NULL;

static esp_lcd_panel_io_handle_t lcd_io = NULL;
static esp_lcd_panel_handle_t lcd_panel = NULL;

static esp_lcd_panel_io_handle_t touch_io = NULL;
static esp_lcd_touch_handle_t touch_handle = NULL;

static lv_indev_t *touch_indev = NULL;
static lv_display_t *display = NULL;

static void *lv_buffer1 = NULL;
static void *lv_buffer2 = NULL;

static esp_timer_handle_t lvgl_tick_timer = NULL;

/* ================= TCA9554 I2C HELPERS ================= */

static esp_err_t i2c_read_register(
    uint8_t reg,
    uint8_t *data,
    size_t length)
{
    return i2c_master_transmit_receive(
        tca_dev,
        &reg,
        1,
        data,
        length,
        100
    );
}

static esp_err_t i2c_write_register(
    uint8_t reg,
    uint8_t value)
{
    uint8_t data[2] = {reg, value};

    return i2c_master_transmit(
        tca_dev,
        data,
        sizeof(data),
        100
    );
}

/* ================= EXPANDER INITIALIZATION ================= */

static esp_err_t expander_init(void)
{
    const i2c_device_config_t config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TCA9554_ADDRESS,
        .scl_speed_hz = 400000,
    };

    ESP_RETURN_ON_ERROR(
        i2c_master_bus_add_device(
            display_i2c_bus,
            &config,
            &tca_dev
        ),
        TAG,
        "TCA9554 initialization failed"
    );

    uint8_t output = 0;
    uint8_t direction = 0;

    ESP_RETURN_ON_ERROR(
        i2c_read_register(
            TCA_REG_OUTPUT,
            &output,
            1
        ),
        TAG,
        "Read TCA output failed"
    );

    ESP_RETURN_ON_ERROR(
        i2c_read_register(
            TCA_REG_CONFIG,
            &direction,
            1
        ),
        TAG,
        "Read TCA config failed"
    );

    /* Configure EXIO1 and EXIO2 as outputs. */

    direction &= (uint8_t)~(
        TCA_TOUCH_RESET_BIT |
        TCA_LCD_RESET_BIT
    );

    ESP_RETURN_ON_ERROR(
        i2c_write_register(
            TCA_REG_CONFIG,
            direction
        ),
        TAG,
        "Configure TCA pins failed"
    );

    /* Set both reset lines high initially. */

    output |= (
        TCA_TOUCH_RESET_BIT |
        TCA_LCD_RESET_BIT
    );

    ESP_RETURN_ON_ERROR(
        i2c_write_register(
            TCA_REG_OUTPUT,
            output
        ),
        TAG,
        "Set reset lines high failed"
    );

    /* Pull reset lines low. */

    output &= (uint8_t)~(
        TCA_TOUCH_RESET_BIT |
        TCA_LCD_RESET_BIT
    );

    ESP_RETURN_ON_ERROR(
        i2c_write_register(
            TCA_REG_OUTPUT,
            output
        ),
        TAG,
        "Reset low failed"
    );

    vTaskDelay(pdMS_TO_TICKS(20));

    /* Release both reset lines. */

    output |= (
        TCA_TOUCH_RESET_BIT |
        TCA_LCD_RESET_BIT
    );

    ESP_RETURN_ON_ERROR(
        i2c_write_register(
            TCA_REG_OUTPUT,
            output
        ),
        TAG,
        "Reset high failed"
    );

    vTaskDelay(pdMS_TO_TICKS(150));

    return ESP_OK;
}

/* ================= LCD DMA COMPLETION CALLBACK ================= */

/*
 * Notify LVGL only after the SPI color transfer
 * has completed.
 */

static bool lcd_color_done(
    esp_lcd_panel_io_handle_t io,
    esp_lcd_panel_io_event_data_t *event_data,
    void *user_ctx)
{
    (void)io;
    (void)event_data;
    (void)user_ctx;

    if (display != NULL) {

        lv_display_flush_ready(display);
    }

    return false;
}

/* ================= LCD FLUSH CALLBACK ================= */

static void lcd_flush_callback(
    lv_display_t *lv_display,
    const lv_area_t *area,
    uint8_t *color_map)
{
    esp_lcd_panel_handle_t panel =
        (esp_lcd_panel_handle_t)
        lv_display_get_user_data(lv_display);

    uint32_t width = area->x2 - area->x1 + 1;
    uint32_t height = area->y2 - area->y1 + 1;

    /* Correct RGB565 byte ordering */
    lv_draw_sw_rgb565_swap(
        color_map,
        width * height
    );

    esp_err_t err = esp_lcd_panel_draw_bitmap(
        panel,
        area->x1,
        area->y1,
        area->x2 + 1,
        area->y2 + 1,
        color_map
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "LCD draw failed: %s",
            esp_err_to_name(err)
        );
    }

    /*
     * Successful SPI transfers complete asynchronously.
     *
     * lcd_color_done() will notify LVGL when the
     * DMA transfer finishes.
     *
     * If submission fails, release LVGL immediately
     * so that the GUI does not remain blocked.
     */

    if (err != ESP_OK) {

        lv_display_flush_ready(lv_display);
    }
}

/* ================= LVGL TICK ================= */

static void lvgl_tick_callback(void *arg)
{
    (void)arg;

    lv_tick_inc(2);
}

static esp_err_t lvgl_tick_start(void)
{
    const esp_timer_create_args_t args = {

        .callback = lvgl_tick_callback,
        .arg = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "lvgl_tick",
    };

    ESP_RETURN_ON_ERROR(
        esp_timer_create(
            &args,
            &lvgl_tick_timer
        ),
        TAG,
        "LVGL timer creation failed"
    );

    esp_err_t err = esp_timer_start_periodic(
        lvgl_tick_timer,
        2000
    );

    if (err != ESP_OK) {

        esp_timer_delete(lvgl_tick_timer);

        lvgl_tick_timer = NULL;
    }

    return err;
}

/* ================= TOUCH READ CALLBACK ================= */

static void touch_read_callback(
    lv_indev_t *indev,
    lv_indev_data_t *data)
{
    (void)indev;

    data->state = LV_INDEV_STATE_RELEASED;

    if (touch_handle == NULL) {

        return;
    }

    /*
     * Do not use stale touch coordinates if
     * communication with the controller fails.
     */

    if (esp_lcd_touch_read_data(touch_handle)
        != ESP_OK) {

        return;
    }

    uint16_t x[1] = {0};
    uint16_t y[1] = {0};
    uint16_t strength[1] = {0};

    uint8_t count = 0;

    bool pressed = esp_lcd_touch_get_coordinates(
        touch_handle,
        x,
        y,
        strength,
        &count,
        1
    );

    if (pressed && count > 0) {

        data->state = LV_INDEV_STATE_PRESSED;

        data->point.x = x[0];
        data->point.y = y[0];
    }
}

/* ================= TOUCH INITIALIZATION ================= */

static esp_err_t touch_init(void)
{
    /*
     * A missing touchscreen should not prevent
     * the LCD and application from starting.
     */

    ESP_LOGI(
        TAG,
        "Probing touchscreen at I2C address 0x53"
    );

    esp_err_t err = i2c_master_probe(
        display_i2c_bus,
        0x53,
        100
    );

    if (err != ESP_OK) {

        ESP_LOGW(
            TAG,
            "Touchscreen probe failed: %s",
            esp_err_to_name(err)
        );

        return err;
    }

    esp_lcd_panel_io_i2c_config_t io_config =
        ESP_LCD_TOUCH_IO_I2C_SPD2010_CONFIG();

    ESP_RETURN_ON_ERROR(
        esp_lcd_new_panel_io_i2c(
            display_i2c_bus,
            &io_config,
            &touch_io
        ),
        TAG,
        "Touch I2C IO failed"
    );

    esp_lcd_touch_config_t touch_config = {

        .x_max = LCD_H_RES,
        .y_max = LCD_V_RES,

        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,

        .levels = {
            .reset = 0,
            .interrupt = 0,
        },

        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
    };

    ESP_RETURN_ON_ERROR(
        esp_lcd_touch_new_i2c_spd2010(
            touch_io,
            &touch_config,
            &touch_handle
        ),
        TAG,
        "SPD2010 touch init failed"
    );

    touch_indev = lv_indev_create();

    if (touch_indev == NULL) {

        return ESP_ERR_NO_MEM;
    }

    lv_indev_set_type(
        touch_indev,
        LV_INDEV_TYPE_POINTER
    );

    lv_indev_set_read_cb(
        touch_indev,
        touch_read_callback
    );

    lv_indev_set_display(
        touch_indev,
        display
    );

    ESP_LOGI(TAG, "Touch initialized");

    return ESP_OK;
}

/* ================= LCD INITIALIZATION ================= */

static esp_err_t lcd_init(void)
{
    ESP_LOGI(TAG, "Initializing LCD");

    /* Initialize TCA9554 and reset controllers. */

    ESP_RETURN_ON_ERROR(
        expander_init(),
        TAG,
        "Expander initialization failed"
    );

    /* ---------- SPI BUS ---------- */

    spi_bus_config_t bus_config =
        SPD2010_PANEL_BUS_QSPI_CONFIG(
            LCD_QSPI_CLK,
            LCD_QSPI_D0,
            LCD_QSPI_D1,
            LCD_QSPI_D2,
            LCD_QSPI_D3,
            LCD_H_RES *
            LCD_BUFFER_LINES *
            sizeof(uint16_t)
        );

    ESP_RETURN_ON_ERROR(
        spi_bus_initialize(
            LCD_SPI_HOST,
            &bus_config,
            SPI_DMA_CH_AUTO
        ),
        TAG,
        "SPI bus initialization failed"
    );

    /* ---------- LCD PANEL IO ---------- */

    esp_lcd_panel_io_spi_config_t io_config =
        SPD2010_PANEL_IO_QSPI_CONFIG(
            LCD_QSPI_CS,
            lcd_color_done,
            NULL
        );

    ESP_RETURN_ON_ERROR(
        esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)LCD_SPI_HOST,
            &io_config,
            &lcd_io
        ),
        TAG,
        "LCD panel IO creation failed"
    );

    /* ---------- LCD PANEL ---------- */

    spd2010_vendor_config_t vendor_config = {

        .init_cmds = NULL,
        .init_cmds_size = 0,

        .flags.use_qspi_interface = 1,
    };

    esp_lcd_panel_dev_config_t panel_config = {

        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor_config,
    };

    ESP_RETURN_ON_ERROR(
        esp_lcd_new_panel_spd2010(
            lcd_io,
            &panel_config,
            &lcd_panel
        ),
        TAG,
        "SPD2010 panel creation failed"
    );

    ESP_RETURN_ON_ERROR(
        esp_lcd_panel_reset(lcd_panel),
        TAG,
        "LCD panel reset failed"
    );

    ESP_RETURN_ON_ERROR(
        esp_lcd_panel_init(lcd_panel),
        TAG,
        "LCD panel init failed"
    );

    ESP_RETURN_ON_ERROR(
        esp_lcd_panel_disp_on_off(
            lcd_panel,
            true
        ),
        TAG,
        "LCD display enable failed"
    );

    /* ---------- BACKLIGHT ---------- */

    const gpio_config_t backlight_config = {

        .pin_bit_mask = 1ULL << LCD_BACKLIGHT,
        .mode = GPIO_MODE_OUTPUT,

        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,

        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_RETURN_ON_ERROR(
        gpio_config(&backlight_config),
        TAG,
        "Backlight GPIO init failed"
    );

    ESP_RETURN_ON_ERROR(
        gpio_set_level(
            LCD_BACKLIGHT,
            1
        ),
        TAG,
        "Backlight enable failed"
    );

    /* ---------- LVGL INITIALIZATION ---------- */

    lv_init();

    display = lv_display_create(
        LCD_H_RES,
        LCD_V_RES
    );

    if (display == NULL) {

        return ESP_ERR_NO_MEM;
    }

    lv_display_set_color_format(
        display,
        LV_COLOR_FORMAT_RGB565
    );

    lv_display_set_user_data(
        display,
        lcd_panel
    );

    lv_display_set_flush_cb(
        display,
        lcd_flush_callback
    );

    /* ---------- LVGL DRAW BUFFERS ---------- */

    const size_t buffer_size =
        LCD_H_RES *
        LCD_BUFFER_LINES *
        sizeof(uint16_t);

    lv_buffer1 = heap_caps_malloc(
        buffer_size,
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );

    lv_buffer2 = heap_caps_malloc(
        buffer_size,
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );

    if (lv_buffer1 == NULL ||
        lv_buffer2 == NULL) {

        heap_caps_free(lv_buffer1);
        heap_caps_free(lv_buffer2);

        lv_buffer1 = NULL;
        lv_buffer2 = NULL;

        return ESP_ERR_NO_MEM;
    }

    lv_display_set_buffers(
        display,
        lv_buffer1,
        lv_buffer2,
        buffer_size,
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );

    /* ---------- LVGL TICK TIMER ---------- */

    ESP_RETURN_ON_ERROR(
        lvgl_tick_start(),
        TAG,
        "LVGL tick initialization failed"
    );

    /* ---------- TOUCHSCREEN ---------- */

    esp_err_t touch_err = touch_init();

    if (touch_err != ESP_OK) {

        ESP_LOGW(
            TAG,
            "Touch unavailable (%s); continuing with LCD only",
            esp_err_to_name(touch_err)
        );
    }

    /*
     * Screen creation remains in ui_init().
     * Do not create application screens here.
     */

    ESP_LOGI(TAG, "LCD and LVGL ready");

    return ESP_OK;
}

/* ================= PUBLIC FUNCTIONS ================= */

esp_err_t display_init(
    i2c_master_bus_handle_t bus_handle)
{
    if (bus_handle == NULL) {

        return ESP_ERR_INVALID_ARG;
    }

    if (display != NULL) {

        return ESP_ERR_INVALID_STATE;
    }

    display_i2c_bus = bus_handle;

    return lcd_init();
}

void display_handler(void)
{
    lv_timer_handler();
}