cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "components")

# A plain idf.py build/flash (including from the IDE) uses the installed
# wearable profile, even when an older project-level sdkconfig is present.
get_filename_component(build_name "${CMAKE_BINARY_DIR}" NAME)
if(build_name STREQUAL "build-sensor")
    set(default_role sensor)
else()
    set(default_role main)
endif()
set(IDF_TARGET esp32c6)
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults;${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.${default_role}.defaults")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32c6_imu_node)
