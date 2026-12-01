idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES dcc_core
                       PRIV_REQUIRES esp_driver_gpio esp_driver_mcpwm esp_timer nvs_flash)
