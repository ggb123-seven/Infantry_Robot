/*
 * Linux 串口封装，面向下位机的 USB 虚拟串口（CDC-ACM）
 * 只负责打开、带超时的读、完整写和关闭，不认识任何协议
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace vision
{
class SerialPort
{
public:
    SerialPort() = default;
    ~SerialPort();
    SerialPort(const SerialPort &) = delete;
    SerialPort &operator=(const SerialPort &) = delete;

    /**
     * @brief 以原始模式打开串口，非阻塞，虚拟串口下波特率不起作用，固定设为 115200
     *
     * @param path 设备路径
     * @return bool 打开并配置成功返回 true，失败时不占用句柄
     */
    bool Open(const std::string &path);

    /**
     * @brief 关闭串口，未打开时无动作
     *
     * @return 无返回值
     */
    void Close();

    /**
     * @brief 查询串口是否已打开
     *
     * @return bool 已打开返回 true
     */
    bool IsOpen() const;

    /**
     * @brief 带超时读取，调用方保证串口已打开
     *
     * @param buf 接收缓冲区
     * @param len 缓冲区容量，单位：字节
     * @param timeout_ms 最长等待时间，单位：ms
     * @return ssize_t 读到的字节数，超时返回 0，设备断开或出错返回 -1
     */
    ssize_t Read(uint8_t *buf, size_t len, int timeout_ms);

    /**
     * @brief 完整写出全部字节，调用方保证串口已打开
     *
     * @param data 待发送数据
     * @param len 数据长度，单位：字节
     * @return bool 全部写出返回 true，出错或等待超时返回 false
     */
    bool WriteAll(const uint8_t *data, size_t len);

private:
    int fd_ = -1;  /* 串口文件描述符 */
};

/**
 * @brief 解析设备路径，路径含 * 时按通配展开并取排序后的第一个匹配
 *
 * @param pattern 设备路径或通配模式
 * @return std::string 解析后的路径，通配无匹配时返回空串
 */
std::string ResolveDevice(const std::string &pattern);
}  // namespace vision
