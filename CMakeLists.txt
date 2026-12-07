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
set(CMAKE_PROJECT_NAME EI)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS ON
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)



# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Code/App/robot.cpp
    Code/App/Music/crt_music.cpp
    Code/Module/Board/Buzzer/brd_buzzer.cpp
    Code/App/Arm/crt_decare.cpp
    Code/Module/Device/Motor/Motor_PD42S1/dvc_motor_pd42s1.cpp
    Code/Module/Device/Motor/Motor_Servo/dvc_motor_servo.cpp
    Code/Module/Device/WS2812/dvc_ws2812.cpp
    Code/Module/Communication/ROS/ros_protocol.cpp
    Code/BSP/Driver/CAN/drv_can.cpp
    Code/BSP/Driver/USB/drv_usb.cpp
    Code/BSP/System/Timestamp/sys_timestamp.cpp
    Code/Module/Algorithm/Basic/alg_basic.cpp
    Code/BSP/Driver/UART/drv_uart.cpp
    Code/Module/Device/OPS/dvc_ops.cpp
    Code/App/Chassis/Mecanum_for_42/crt_mw_v2.cpp
    Code/Module/Algorithm/PID/alg_pid.cpp
    
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Code/App
    Code/App/Arm
    Code/App/Music
    Code/Module/Board/Buzzer
    Code/Module/Device/Motor/Motor_PD42S1
    Code/Module/Device/Motor/Motor_Servo
    Code/Module/Device/WS2812
    Code/Module/Communication/ROS
    Code/BSP/Driver/CAN
    Code/BSP/Driver/USB
    Code/BSP/System/Timestamp
    Code/Module/Algorithm/Basic
    Code/BSP/Driver/UART
    Code/Module/Device/OPS
    Code/App/Chassis/Mecanum_for_42
    Code/Module/Algorithm/PID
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
