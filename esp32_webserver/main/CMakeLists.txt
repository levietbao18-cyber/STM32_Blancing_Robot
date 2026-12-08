idf_component_register(SRCS "esp32_webserver.c"
                       INCLUDE_DIRS "."
                       REQUIRES nvs_flash esp_netif esp_event esp_wifi esp_http_server esp_driver_uart esp_timer esp_hw_support
                       EMBED_FILES "index.html")