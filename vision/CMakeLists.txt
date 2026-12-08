cmake_minimum_required(VERSION 3.16)
project(infantry_vision LANGUAGES CXX)

# 链路层第一阶段只依赖标准库和 POSIX，相机与识别模块后续再接入
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)
include_directories(${CMAKE_CURRENT_SOURCE_DIR})

find_package(Threads REQUIRED)

# 协议层：帧编解码，纯函数，不依赖串口
add_library(vision_protocol STATIC protocol/crc.cpp protocol/frame.cpp protocol/messages.cpp)

# 硬件层：串口与上下位机链路线程
add_library(vision_io STATIC io/serial_port.cpp io/host_link.cpp)
target_link_libraries(vision_io PUBLIC vision_protocol Threads::Threads)

# 联调程序：只下发零命令，用于确认链路通畅
add_executable(link_demo apps/link_demo.cpp)
target_link_libraries(link_demo PRIVATE vision_io)

# 协议单元测试：脱机运行，不需要下位机
enable_testing()
add_executable(test_protocol tests/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE vision_protocol)
add_test(NAME protocol COMMAND test_protocol)
