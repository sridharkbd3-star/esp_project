idf_component_register(
    SRCS
        "my_first_esp32.c"
        "app.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        board
        display
        ui
        sensor_service
        i2c_scanner
        speaker_test
        microphone
        esp_driver_i2c
        voice_recognition
        ble_service
        wifi_service
        ota_service
        app_update
        freertos
        log
)