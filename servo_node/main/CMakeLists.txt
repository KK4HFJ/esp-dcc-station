# The broker's CA certificate for mqtts, if you put one in servo_node/main/mqtt_ca.pem (not committed).
set(embed "")
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/mqtt_ca.pem)
  set(embed "mqtt_ca.pem")
endif()

# esp_driver_gpio: in IDF 5.4 driver/ledc.h includes driver/gpio.h, but esp_driver_ledc doesn't pass
# it on to its users (found by code's first build, 4 Dec).
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES servo_core
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash mqtt esp_driver_gpio esp_driver_ledc esp_driver_i2c
                       EMBED_TXTFILES ${embed})

if(embed)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_MQTT_CA=1)
endif()
