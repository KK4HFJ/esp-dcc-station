idf_component_register(SRCS "dcc_rmt.c"
                       INCLUDE_DIRS "include"
                       REQUIRES dcc_core esp_driver_rmt
                       PRIV_REQUIRES log freertos esp_hw_support esp_rom)
