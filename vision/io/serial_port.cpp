/*
 * Linux 串口实现，termios 原始模式加 poll 超时读
 * 设备拔出时 poll 返回 POLLERR 或 POLLHUP，读接口返回 -1，由上层负责重连
 */

/* Includes ---------------------------------------------------------------------- */
#include "io/serial_port.hpp"

#include <fcntl.h>
#include <glob.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>

namespace vision
{
/* Private define ---------------------------------------------------------------- */
namespace
{
constexpr int kWriteWaitMs = 10;  /* 写缓冲满时等待可写的最长时间，单位：ms */
}  // namespace

/* Exported functions ------------------------------------------------------------ */
SerialPort::~SerialPort()
{
    Close();
}

bool SerialPort::Open(const std::string &path)
{
    fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0)
    {
        return false;
    }

    /* 原始模式：关闭回显、行缓冲与流控，读不阻塞 */
    termios tio{};
    if (tcgetattr(fd_, &tio) != 0)
    {
        Close();
        return false;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    if (tcsetattr(fd_, TCSANOW, &tio) != 0)
    {
        Close();
        return false;
    }

    /* 丢弃打开前残留的数据 */
    tcflush(fd_, TCIOFLUSH);
    return true;
}

void SerialPort::Close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::IsOpen() const
{
    return fd_ >= 0;
}

ssize_t SerialPort::Read(uint8_t *buf, size_t len, int timeout_ms)
{
    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret < 0)
    {
        return (errno == EINTR) ? 0 : -1;
    }
    if (ret == 0)
    {
        return 0;
    }
    if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
    {
        return -1;
    }

    /* poll 报告可读却读到 0 字节，说明对端已断开 */
    const ssize_t n = ::read(fd_, buf, len);
    if (n < 0)
    {
        return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
    }
    return (n == 0) ? -1 : n;
}

bool SerialPort::WriteAll(const uint8_t *data, size_t len)
{
    size_t sent = 0;
    while (sent < len)
    {
        const ssize_t n = ::write(fd_, data + sent, len - sent);
        if (n > 0)
        {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR)
        {
            continue;
        }
        if (n < 0 && errno == EAGAIN)
        {
            /* 写缓冲暂满，短暂等待可写，超时按链路故障处理 */
            pollfd pfd{};
            pfd.fd = fd_;
            pfd.events = POLLOUT;
            if (::poll(&pfd, 1, kWriteWaitMs) > 0)
            {
                continue;
            }
        }
        return false;
    }
    return true;
}

std::string ResolveDevice(const std::string &pattern)
{
    if (pattern.find('*') == std::string::npos)
    {
        return pattern;
    }

    /* 通配展开：glob 默认按字典序排序 */
    glob_t result{};
    std::string path;
    if (glob(pattern.c_str(), 0, nullptr, &result) == 0 && result.gl_pathc > 0)
    {
        path = result.gl_pathv[0];
    }
    globfree(&result);
    return path;
}
}  // namespace vision
