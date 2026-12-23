idf_component_register(SRCS "main.c" "ota_srv.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_sdr sdr_os esp_timer esp_wifi esp_netif esp_event esp_http_server app_update nvs_flash)
