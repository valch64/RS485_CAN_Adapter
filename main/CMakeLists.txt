idf_component_register(
    SRCS "main.c" "settings.c" "pylon.c" "responder.c" "can_rx.c" "pylon_resp.c" "net.c" "web.c" "mqtt_ha.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash esp_wifi esp_netif esp_event esp_http_server esp_timer esp_driver_uart esp_driver_gpio esp_driver_twai
             app_update mqtt esp_system lwip esp_hw_support
)

# bounded snprintf() truncation is intentional; gcc 15 would turn the warning into an error
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-format-truncation)
