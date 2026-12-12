/*
 * 手动 USB 复位工具：验证复位后相机能否重新枚举，之后再跑 camera_demo 确认能否重新出图
 * 用法：usb_reset_tool [vid:pid=2bdf:0001]
 * 必须在没有程序打开相机时运行（camera_demo 等都已退出）
 */

/* Includes ---------------------------------------------------------------------- */
#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "io/usb_reset.hpp"

int main(int argc, char **argv)
{
    unsigned int vid = 0x2bdf;
    unsigned int pid = 0x0001;
    if (argc > 1 && std::sscanf(argv[1], "%x:%x", &vid, &pid) != 2)
    {
        std::fprintf(stderr, "参数格式应为 vid:pid，例如 2bdf:0001\n");
        return 2;
    }

    vision::UsbLocation before;
    if (!vision::UsbFind(static_cast<uint16_t>(vid), static_cast<uint16_t>(pid), &before))
    {
        std::fprintf(stderr, "复位前未找到 %04x:%04x\n", vid, pid);
        return 1;
    }
    std::printf("复位前：总线 %03d 设备 %03d\n", before.bus, before.dev);

    std::string err;
    const auto begin = std::chrono::steady_clock::now();
    const bool ok = vision::UsbReset(static_cast<uint16_t>(vid), static_cast<uint16_t>(pid), &err);
    const double reset_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    if (!ok)
    {
        std::fprintf(stderr, "复位失败（%.1fms）：%s\n", reset_ms, err.c_str());
        return 1;
    }
    std::printf("复位完成，耗时 %.1fms\n", reset_ms);

    /* 等设备重新出现在 sysfs，最多 3 秒；端口复位通常保留原设备号，这里仍按重新枚举处理 */
    for (int waited = 0; waited <= 3000; waited += 50)
    {
        vision::UsbLocation after;
        if (vision::UsbFind(static_cast<uint16_t>(vid), static_cast<uint16_t>(pid), &after))
        {
            std::printf("复位后 %dms 内可见：总线 %03d 设备 %03d\n", waited, after.bus, after.dev);
            return 0;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::fprintf(stderr, "复位后 3 秒内设备没有重新出现\n");
    return 1;
}
