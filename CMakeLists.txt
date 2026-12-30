cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS "components")

# A direct idf.py -B build-sensor flash must use the same image as the
# profile helper. Older checkout-level sdkconfigs route UART0 to the V1 IMU.
get_filename_component(build_name "${CMAKE_BINARY_DIR}" NAME)
set(IDF_TARGET esp32c6)
if(NOT DEFINED SDKCONFIG)
    set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")
endif()
if(NOT DEFINED SDKCONFIG_DEFAULTS)
    set(default_role main)
    if(build_name STREQUAL "build-sensor")
        set(default_role sensor)
    elseif(build_name STREQUAL "build" AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig")
        # Preserve the role chosen in an older plain build on first migration.
        file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig" previous_sensor
             REGEX "^CONFIG_IMU_DEVICE_ID=1$")
        if(previous_sensor)
            set(default_role sensor)
        endif()
    endif()
    set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults;${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.${default_role}.defaults")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32c6_imu_node)
