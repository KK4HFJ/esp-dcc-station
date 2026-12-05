# crossing-node: one grade crossing (phase 5c): IR sensors between the rails, alternating red lamps,
# a bell, a servo gate; MQTT for state, commands and (with the simulator) the sensors. Classic ESP32.
#   idf.py set-target esp32 && idf.py menuconfig && idf.py build flash monitor
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../components/crossing_core)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(crossing-node)
