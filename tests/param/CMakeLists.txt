# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

# Use the module from this repository so the test builds standalone.
list(APPEND ZEPHYR_EXTRA_MODULES ${CMAKE_CURRENT_LIST_DIR}/../..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(dronecan_param)

# Makes the test sensor a sensor the module knows
zephyr_include_directories(include)

target_sources(app PRIVATE src/main.c src/getset.c src/shell.c src/test_sensor.c)
if(CONFIG_SETTINGS_NONE)
  target_sources(app PRIVATE src/nostorage.c)
else()
  target_sources(app PRIVATE src/storage.c src/execute.c)
endif()
# The parameter table is internal to the module
target_include_directories(app PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../src)
