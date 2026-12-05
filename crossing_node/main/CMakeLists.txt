# The broker's CA certificate for mqtts, if you put one in crossing_node/main/mqtt_ca.pem (not committed).
set(embed "")
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/mqtt_ca.pem)
  set(embed "mqtt_ca.pem")
endif()

# esp_driver_gpio: we use gpio.h directly, and IDF 5.4's ledc.h includes it without passing it on.
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES crossing_core
                       PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash mqtt esp_driver_gpio esp_driver_ledc
                       EMBED_TXTFILES ${embed})

if(embed)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_MQTT_CA=1)
endif()
