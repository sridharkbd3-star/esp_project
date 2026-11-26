
idf_component_register(
    SRCS
        "sensor_service.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        qmi8658
        bmp280
        max30102
        esp_driver_i2c
        freertos
        esp_timer
        log
)
