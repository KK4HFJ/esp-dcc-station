# dcc-decoder-node: a second ESP32 that listens to the station's DCC signal (3.3 V logic, one
# wire) and acts like a loco decoder: a ULN2003 + 28BYJ-48 stepper is the "motor", LEDs are
# the functions. Build it from this folder: idf.py set-target esp32 && idf.py build flash monitor
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS ${CMAKE_CURRENT_LIST_DIR}/../components/dcc_core)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(dcc-decoder-node)
