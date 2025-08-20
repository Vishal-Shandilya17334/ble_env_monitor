idf_component_register(
    SRCS "ble_env_service.c"
    INCLUDE_DIRS "."
    REQUIRES nvs_flash bt
)
