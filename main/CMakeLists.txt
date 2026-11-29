idf_component_register(
    SRCS "main.cpp" "custom_detection.cpp" "web_server.cpp" "fc_mavlink.cpp" "fc_command_centre.cpp" "auto_flight.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_timer esp32-camera esp_wifi esp_event esp_netif nvs_flash esp_http_server esp_mm
             esp_driver_uart esp_driver_gpio
)
