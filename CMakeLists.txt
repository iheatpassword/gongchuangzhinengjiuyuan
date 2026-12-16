cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME H7a)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
option(W25Q128_SELFTEST "Build standalone USART1 flash test firmware" OFF)
if(W25Q128_SELFTEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE W25Q128_SELFTEST)
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/App/log/app_log.c
    Core/App/log/comm.c
    Core/App/log/host_protocol.c
    Core/App/motor_control/heading_control.c
    Core/App/motor_control/motor_control.c
    Core/App/uart_icm42688/uart_icm42688.c
Core/App/n10_lidar/n10_protocol.c
Core/App/n10_lidar/n10_lidar.c
Core/App/n10_lidar/n10_safety.c
    Core/BSP/platform_gpio.c
    Core/BSP/platform_tim.c

    Core/BSP/uart/uart_base.c
    Core/BSP/uart/uart_protocol.c
    Core/BSP/uart/uart_stm32.c
    Core/BSP/uart/uart_board_init.c

    Core/BSP/led/led_base.c
    Core/BSP/led/led_gpio.c
    Core/BSP/led/led_board_init.c

    Core/BSP/encoder/encoders.c
    Core/BSP/pid/pid.c
    Core/BSP/storage/storage.c
    Core/BSP/watchdog/watchdog.c

    Core/BSP/motor/motor_base.c
    Core/BSP/motor/motor_servo.c
    Core/BSP/motor/motor_tb6612.c
    Core/BSP/motor/motor_board_init.c

    Core/BSP/key/keys.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/App
    Core/App/motor_control
    Core/App/uart_icm42688
    Core/App/n10_lidar
    Core/BSP
    Core/BSP/uart
    Core/BSP/led
    Core/BSP/key
    Core/BSP/encoder
    Core/BSP/pid
    Core/BSP/storage
    Core/BSP/watchdog
    Core/BSP/motor
)

target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "-u" "_printf_float"
    "-Wl,--section-start=.dma_buffer=0x24000000"
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
