/* Includes ---------------------------------------------------------------------- */
#include "io/usb_reset.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef __linux__
#include <dirent.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace vision
{
namespace
{
void SetErr(std::string *err, const std::string &msg)
{
    if (err != nullptr)
    {
        *err = msg;
    }
}

#ifdef __linux__
/* 读 sysfs 属性文件的第一行，失败返回 false */
bool ReadAttr(const std::string &dir, const char *name, char *buf, size_t size)
{
    const std::string path = dir + "/" + name;
    FILE *fp = std::fopen(path.c_str(), "r");
    if (fp == nullptr)
    {
        return false;
    }
    const bool ok = std::fgets(buf, static_cast<int>(size), fp) != nullptr;
    std::fclose(fp);
    return ok;
}

/* 读 sysfs 中的数字属性；idVendor、idProduct 是十六进制文本，busnum、devnum 是十进制文本 */
bool ReadNumber(const std::string &dir, const char *name, int base, unsigned long *value)
{
    char buf[32];
    if (!ReadAttr(dir, name, buf, sizeof(buf)))
    {
        return false;
    }
    char *end = nullptr;
    errno = 0;
    *value = std::strtoul(buf, &end, base);
    return errno == 0 && end != buf;
}
#endif
}  // namespace

bool UsbFind(uint16_t vid, uint16_t pid, UsbLocation *loc)
{
#ifdef __linux__
    const char *root = "/sys/bus/usb/devices";
    DIR *dir = opendir(root);
    if (dir == nullptr)
    {
        return false;
    }
    bool found = false;
    while (!found)
    {
        const dirent *entry = readdir(dir);
        if (entry == nullptr)
        {
            break;
        }
        /* 跳过 . 和 ..；名字带冒号的是接口节点（如 6-1.3:1.0），没有 idVendor，也跳过 */
        if (entry->d_name[0] == '.' || std::strchr(entry->d_name, ':') != nullptr)
        {
            continue;
        }
        const std::string path = std::string(root) + "/" + entry->d_name;
        unsigned long v = 0;
        unsigned long p = 0;
        unsigned long bus = 0;
        unsigned long dev = 0;
        if (!ReadNumber(path, "idVendor", 16, &v) || !ReadNumber(path, "idProduct", 16, &p) || v != vid ||
            p != pid)
        {
            continue;
        }
        if (!ReadNumber(path, "busnum", 10, &bus) || !ReadNumber(path, "devnum", 10, &dev))
        {
            continue;
        }
        if (loc != nullptr)
        {
            loc->bus = static_cast<int>(bus);
            loc->dev = static_cast<int>(dev);
        }
        found = true;
    }
    closedir(dir);
    return found;
#else
    (void)vid;
    (void)pid;
    (void)loc;
    return false;
#endif
}

bool UsbReset(uint16_t vid, uint16_t pid, std::string *err)
{
#ifdef __linux__
    UsbLocation loc;
    if (!UsbFind(vid, pid, &loc))
    {
        char msg[64];
        std::snprintf(msg, sizeof(msg), "未找到设备 %04x:%04x", vid, pid);
        SetErr(err, msg);
        return false;
    }

    char path[64];
    std::snprintf(path, sizeof(path), "/dev/bus/usb/%03d/%03d", loc.bus, loc.dev);
    /* 复位需要对设备节点有写权限；海康 SDK 安装的 udev 规则已把相机节点设为所有人可读写 */
    const int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
    {
        SetErr(err, std::string("打开 ") + path + " 失败: " + std::strerror(errno));
        return false;
    }
    const int ret = ioctl(fd, USBDEVFS_RESET, 0);
    const int saved_errno = errno;
    close(fd);
    if (ret != 0)
    {
        SetErr(err, std::string("复位 ") + path + " 失败: " + std::strerror(saved_errno));
        return false;
    }
    return true;
#else
    (void)vid;
    (void)pid;
    SetErr(err, "当前平台不支持 USB 复位");
    return false;
#endif
}
}  // namespace vision
