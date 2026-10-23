idf_component_register(
    SRCS "main.c" "custom_detection.cpp" "web_server.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_timer esp32-camera esp_wifi esp_event esp_netif nvs_flash esp_http_server
)
