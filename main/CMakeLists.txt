# The broker's CA certificate for mqtts, if you put one in main/mqtt_ca.pem (not committed).
set(embed "")
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/mqtt_ca.pem)
  set(embed "mqtt_ca.pem")
endif()

idf_component_register(SRCS "main.c" "net.c" "console.c" "mqtt_link.c" "tracks_hw.c" "store.c"
                       INCLUDE_DIRS "."
                       REQUIRES dcc_core dcc_rmt dcc_station layout_mqtt
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash lwip vfs mqtt
                                     esp_driver_uart esp_driver_usb_serial_jtag
                                     esp_driver_gpio esp_driver_ledc esp_adc esp_timer espcoredump
                       EMBED_TXTFILES ${embed})

if(embed)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_MQTT_CA=1)
endif()
