
idf_component_register(
    SRCS
        "display.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        board
        lvgl
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_spi
        esp_lcd
        esp_timer
        esp_lcd_spd2010
        esp_lcd_touch
        esp_lcd_touch_spd2010
)
