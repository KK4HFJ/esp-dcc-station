# servo-node: moves the station's SERVO turnouts over MQTT (phase 5b). A classic ESP32 with servos
# on its own pins (LEDC) or on PCA9685 boards. Build it from this folder:
#   idf.py set-target esp32 && idf.py menuconfig && idf.py build flash monitor
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../components/servo_core)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(servo-node)
