idf_component_register(
    SRCS
        "wifi_service.c"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_common

    PRIV_REQUIRES
        esp_wifi
        esp_event
        esp_netif
        esp_http_client
        esp-tls
        mbedtls
        nvs_flash
        freertos
        log
        lwip
)