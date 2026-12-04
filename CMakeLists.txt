# ====================================================================================
# pico_common_sensors_lib — header-only sensor drivers for Pico / Pico W / Pico 2 W
#
# Use as a library:
#     add_subdirectory(path/to/pico_common_sensors_lib)
#     target_link_libraries(my_app pico_common_sensors_lib)
#
# Built with example programs when this directory is the top-level project.
# ====================================================================================

cmake_minimum_required(VERSION 3.13)

set(PICO_COMMON_SENSORS_VERSION 0.2.0)

# ------------------------------------------------------------------------------------
# Top-level only: bring in the Pico SDK. When used via add_subdirectory(), the parent
# project has already done this and must not be re-initialised.
# ------------------------------------------------------------------------------------
if (CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(CMAKE_C_STANDARD 11)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

    if (NOT DEFINED PICO_SDK_PATH AND NOT DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_FETCH_FROM_GIT ON)
    endif()
    set(PICOTOOL_FETCH_FROM_GIT_PATH "${CMAKE_SOURCE_DIR}/.pico-deps" CACHE PATH "Shared picotool path")

    # Default board; override with -DPICO_BOARD=pico_w etc.
    if (NOT PICO_BOARD)
        set(PICO_BOARD pico2_w CACHE STRING "Board type")
    endif()

    include(pico_sdk_import.cmake)
    project(pico_common_sensors_lib VERSION ${PICO_COMMON_SENSORS_VERSION} LANGUAGES C CXX ASM)
    pico_sdk_init()
    set(PCS_TOP_LEVEL ON)
endif()

# ------------------------------------------------------------------------------------
# Library (header-only, INTERFACE like the Pico SDK's own libraries)
# ------------------------------------------------------------------------------------
add_library(pico_common_sensors_lib INTERFACE)

target_include_directories(pico_common_sensors_lib INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_link_libraries(pico_common_sensors_lib INTERFACE
    pico_stdlib
    pico_flash
    hardware_i2c
    hardware_adc
    hardware_flash
    hardware_sync
    hardware_uart
)

# ------------------------------------------------------------------------------------
# Example programs (top-level only). Each one is its own .uf2 in the build folder.
# ------------------------------------------------------------------------------------
if (PCS_TOP_LEVEL)
    set(PCS_EXAMPLES
        greenhouse:src/main.cpp
        ds18b20:src/onewire.cpp
        ph:src/DFROBOT_PH_TEST.cpp
        ec:src/DFROBOT_EC_TEST.cpp
        ultrasonic:src/DFROBOT_ULTRASONIC_TEST.cpp
        nutrient_tank:src/NUTRIENT_TANK_TEST.cpp
    )

    foreach(entry ${PCS_EXAMPLES})
        string(REPLACE ":" ";" parts ${entry})
        list(GET parts 0 name)
        list(GET parts 1 source)
        set(target pcs_example_${name})

        add_executable(${target} ${source})
        target_link_libraries(${target} pico_common_sensors_lib)
        target_compile_options(${target} PRIVATE -Wall -Wextra)

        pico_set_program_name(${target} ${target})
        pico_set_program_version(${target} "${PICO_COMMON_SENSORS_VERSION}")
        pico_enable_stdio_uart(${target} 0)
        pico_enable_stdio_usb(${target} 1)
        pico_add_extra_outputs(${target})
    endforeach()
endif()
