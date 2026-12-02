idf_component_register(
    SRCS "ota_service.c"
    INCLUDE_DIRS "."
    REQUIRES esp_common
    PRIV_REQUIRES
        app_update
        esp_app_format
        esp_http_client
        esp_https_ota
        esp_partition
        esp_system
        mbedtls
        json
        freertos
        heap
        log
        esp_wifi
        lwip
)