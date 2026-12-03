idf_component_register(
    SRCS "app_main.c"
    INCLUDE_DIRS "."
    REQUIRES tflink routing camera driver esp_wifi esp_netif esp_event esp_timer esp_psram nvs_flash lwip
)
