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
set(CMAKE_PROJECT_NAME Chassis_3508)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
    App/Infantry_Chassis.c
    App/Infantry_Chassis.h)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# 各工程共用的 BSP / Devices / Algorithm / Link 放在 RM_Infantry/Shared，不在本工程目录内
get_filename_component(SHARED_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../Shared" ABSOLUTE)
if(NOT EXISTS "${SHARED_DIR}")
    message(FATAL_ERROR "Shared code directory not found: ${SHARED_DIR}")
endif()

# yaw RS05 的 ID、方向、中值只在云台板工程的 gimbal_config.h 里存一份，robot.c 算云台相对角要用（只 include 这一个头文件）
get_filename_component(GIMBAL_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../Test_Module/Gimbal/Gimbal_test_RS05/App/gimbal" ABSOLUTE)
if(NOT EXISTS "${GIMBAL_CONFIG_DIR}/gimbal_config.h")
    message(FATAL_ERROR "Gimbal config not found: ${GIMBAL_CONFIG_DIR}/gimbal_config.h")
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # 本工程的应用层：装配层（底盘模块的文件在上面 add_executable 里）
    App/robot.c
    App/ins/ins.c
    App/USB/USB.c

    # 底盘用到的公共代码：板间通信（和云台板共用一份）、M3508 驱动、RS05 驱动（只用来收 yaw 的反馈）、PID、限幅；
    # 第二版板子上的 IMU（BMI088 + 姿态解算，Attitude 引用了 IST8310，所以一起编）和 USB 波形
    ${SHARED_DIR}/Link/chassis_link.c
    ${SHARED_DIR}/Devices/RS05/rs05.c
    ${SHARED_DIR}/Devices/DJI_Driver/dji_motor.c
    ${SHARED_DIR}/Devices/DJI_Driver/dji_motor_manager.c
    ${SHARED_DIR}/Devices/DJI_Driver/dji_m3508.c
    ${SHARED_DIR}/Devices/DJI_Driver/motor_control.c
    ${SHARED_DIR}/Algorithm/PID.c
    ${SHARED_DIR}/Algorithm/user_math.c
    ${SHARED_DIR}/BSP/can_bus.c
    ${SHARED_DIR}/BSP/vofa.c
    ${SHARED_DIR}/Algorithm/Attitude.c
    ${SHARED_DIR}/Devices/BMI088/BMI088.c
    ${SHARED_DIR}/Devices/IST8310/IST8310.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    App
    App/ins
    App/USB

    ${SHARED_DIR}/Link
    ${SHARED_DIR}/Devices/RS05
    ${SHARED_DIR}/Devices/BMI088
    ${SHARED_DIR}/Devices/IST8310
    ${SHARED_DIR}/Devices/DJI_Driver
    ${SHARED_DIR}/Algorithm
    ${SHARED_DIR}/BSP
    ${GIMBAL_CONFIG_DIR}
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
