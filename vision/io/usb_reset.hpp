/*
 * USB 端口复位：按 vid:pid 在 sysfs 中找到设备，通过 usbfs 的 USBDEVFS_RESET 让主机重新初始化该设备
 * 只依赖 Linux 内核接口，不依赖海康 SDK，也不依赖 libusb
 * 调用方必须保证复位时没有句柄在用该设备，否则 SDK 侧的状态不可预期
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <cstdint>
#include <string>

namespace vision
{
struct UsbLocation
{
    int bus = 0;  /* 总线号，对应 /dev/bus/usb/BBB */
    int dev = 0;  /* 设备号，对应 /dev/bus/usb/BBB/DDD，重新枚举后可能变化 */
};

/**
 * @brief 按 vid:pid 查找已枚举的 USB 设备，有多个时返回遍历到的第一个
 *
 * @param vid 厂商号，海康相机为 0x2bdf
 * @param pid 产品号
 * @param loc 输出设备位置，可为空
 * @return bool 找到返回 true
 */
bool UsbFind(uint16_t vid, uint16_t pid, UsbLocation *loc);

/**
 * @brief 对 vid:pid 对应的设备执行一次端口复位，阻塞到内核完成复位
 *
 * @param vid 厂商号
 * @param pid 产品号
 * @param err 失败原因，可为空
 * @return bool 复位成功返回 true；非 Linux 平台始终返回 false
 */
bool UsbReset(uint16_t vid, uint16_t pid, std::string *err);
}  // namespace vision
