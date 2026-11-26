
idf_component_register(
    SRCS
        "bmp280.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_driver_i2c
        freertos
        esp_common
        log
)
