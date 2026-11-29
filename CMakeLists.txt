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
set(CMAKE_PROJECT_NAME Infantry_Robot)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    # LwRB v3.2.0 手动移植第三方源码，非 STM32CubeMX/HAL 生成代码
    Middlewares/Third_Party/RingBuffer/src/ringbuffer/ringbuffer.c

    # User/bsp 源文件
    User/bsp/can.c
    User/bsp/gpio.c
    User/bsp/imu.c
    User/bsp/mm.c
    User/bsp/time.c
    User/bsp/uart.c
    User/bsp/usb.c

    # User/component 源文件
    User/component/FreeRTOS_CLI.c
    User/component/crc16.c
    User/component/crc8.c
    User/component/filter.c
    User/component/frame_protocol.c
    User/component/madgwick_ahrs.c
    User/component/mixer.c
    User/component/pid.c
    User/component/SMC/slidingmodec.c
    User/component/user_math.c

    # User/device 源文件
    User/device/can_devices.c
    User/device/bmi088.c
    User/device/dr16.c
    User/device/host_link.c
    User/device/motor.c
    User/device/motor_rm.c

    # User/module 源文件
    User/module/chassis.c
    User/module/cmd.c
    User/module/config.c
    User/module/fault_detect.c
    User/module/feeder.c
    User/module/gimbal.c
    User/module/ins.c
    User/module/power.c
    User/module/shoot.c
    User/module/trigger.c

    # User/task 源文件
    User/task/can_task.c
    User/task/cli.c
    User/task/dr16_task.c
    User/task/gimbal_debug_log.c
    User/task/host_link.c
    User/task/init.c
    User/task/ins_task.c
    User/task/motor_chassis.c
    User/task/motor_gimbal.c
    User/task/motor_shoot.c
    User/task/motor_trigger.c
    User/task/user_task.c

    # 现有 LED 任务
    applications/blue_led_task.c
    applications/green_led_task.c
    applications/red_led_task.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Middlewares/Third_Party/RingBuffer/src/include
    Drivers/CMSIS/DSP/Include
    User
    applications
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM4
    __FPU_PRESENT=1U
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
