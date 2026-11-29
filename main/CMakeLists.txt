idf_component_register(SRCS "main.c" "net.c" "console.c"
                       INCLUDE_DIRS "."
                       REQUIRES dcc_core dcc_rmt dcc_station
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash lwip vfs
                                     esp_driver_uart esp_driver_usb_serial_jtag)
