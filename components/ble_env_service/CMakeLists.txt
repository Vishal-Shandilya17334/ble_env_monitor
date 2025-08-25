idf_component_register(SRCS "ble_env_service.c"
                       INCLUDE_DIRS "."
                       REQUIRES bt nvs_flash esp_timer log)
