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

# USB 复位：按 vid:pid 对设备做端口复位，只依赖 Linux usbfs，不依赖海康 SDK
add_library(vision_usb STATIC io/usb_reset.cpp)

# 手动复位工具：验证复位后相机能否重新枚举、重新出图
add_executable(usb_reset_tool apps/usb_reset_tool.cpp)
target_link_libraries(usb_reset_tool PRIVATE vision_usb)

# 联调程序：只下发零命令，用于确认链路通畅
add_executable(link_demo apps/link_demo.cpp)
target_link_libraries(link_demo PRIVATE vision_io)

# 压力测试：绕过 HostLink 线程直接逐帧核对状态帧连续性与到达间隔，只下发零命令
add_executable(link_stress apps/link_stress.cpp)
target_link_libraries(link_stress PRIVATE vision_io)

# 相机层：依赖海康 MVS SDK，找不到时跳过，不影响链路层与测试的构建
set(MVS_ROOT "/opt/MVS" CACHE PATH "海康 MVS SDK 安装目录")
find_path(MVS_INCLUDE_DIR MvCameraControl.h HINTS ${MVS_ROOT}/include)
find_library(MVS_LIBRARY MvCameraControl
  HINTS ${MVS_ROOT}/lib/aarch64 ${MVS_ROOT}/lib/64 ${MVS_ROOT}/lib)
if(MVS_INCLUDE_DIR AND MVS_LIBRARY)
  add_library(vision_camera STATIC io/hik_camera.cpp)
  target_include_directories(vision_camera PRIVATE ${MVS_INCLUDE_DIR})
  target_link_libraries(vision_camera PUBLIC ${MVS_LIBRARY} vision_usb Threads::Threads)

  # 相机联调程序：只取图，打印帧率与统计
  add_executable(camera_demo apps/camera_demo.cpp)
  target_link_libraries(camera_demo PRIVATE vision_camera)
else()
  message(STATUS "未找到 MVS SDK，跳过相机模块（可用 -DMVS_ROOT=... 指定）")
endif()

# 协议单元测试：脱机运行，不需要下位机
enable_testing()
add_executable(test_protocol tests/test_protocol.cpp)
target_link_libraries(test_protocol PRIVATE vision_protocol)
add_test(NAME protocol COMMAND test_protocol)

# 软件回环测试：用伪终端模拟下位机，只能在 Linux 下编译
if(UNIX)
  add_executable(test_loopback tests/test_loopback.cpp)
  target_link_libraries(test_loopback PRIVATE vision_io)
  add_test(NAME loopback COMMAND test_loopback)
  set_tests_properties(loopback PROPERTIES TIMEOUT 60)
endif()
