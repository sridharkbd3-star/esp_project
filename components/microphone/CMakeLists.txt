
idf_component_register(
    SRCS "microphone.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2s freertos log
)
