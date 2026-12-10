/*
 * 相机联调程序：只取图，不连下位机
 * 用法：camera_demo [秒数=10] [曝光us=5000] [增益=0] [保存路径.ppm]
 * 每秒打印帧率、分辨率与统计；给了保存路径则结束时存最后一帧
 */

/* Includes ---------------------------------------------------------------------- */
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "io/hik_camera.hpp"

static bool SavePpm(const char *path, const vision::CameraFrame &frame)
{
    FILE *fp = std::fopen(path, "wb");
    if (fp == nullptr)
    {
        return false;
    }
    std::fprintf(fp, "P6\n%d %d\n255\n", frame.width, frame.height);
    const size_t pixels = static_cast<size_t>(frame.width) * static_cast<size_t>(frame.height);
    for (size_t i = 0; i < pixels; i++)
    {
        /* BGR 转 RGB 后写出 */
        const unsigned char rgb[3] = {frame.bgr[i * 3 + 2], frame.bgr[i * 3 + 1], frame.bgr[i * 3]};
        std::fwrite(rgb, 1, 3, fp);
    }
    std::fclose(fp);
    return true;
}

int main(int argc, char **argv)
{
    const int seconds = (argc > 1) ? std::atoi(argv[1]) : 10;
    vision::HikCameraConfig config;
    if (argc > 2)
    {
        config.exposure_us = std::atof(argv[2]);
    }
    if (argc > 3)
    {
        config.gain = std::atof(argv[3]);
    }
    const char *save_path = (argc > 4) ? argv[4] : nullptr;

    vision::HikCamera camera(config);
    camera.Start();

    vision::CameraFrame frame;
    uint64_t last_seq = 0;
    uint64_t last_count = 0;
    uint64_t gaps = 0;           /* 相机帧号不连续的次数 */
    uint32_t last_frame_num = 0;
    bool have_frame_num = false;
    auto next_report = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    const auto end_time = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
    uint64_t got = 0;

    while (std::chrono::steady_clock::now() < end_time)
    {
        if (camera.GetLatestFrame(frame, last_seq))
        {
            last_seq = frame.seq;
            got++;
            if (have_frame_num && frame.frame_num != last_frame_num + 1)
            {
                gaps++;
            }
            last_frame_num = frame.frame_num;
            have_frame_num = true;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        if (std::chrono::steady_clock::now() >= next_report)
        {
            next_report += std::chrono::seconds(1);
            const vision::CameraStats s = camera.GetStats();
            std::printf("连接=%d 本秒取到=%llu %dx%d 发布=%llu 超时=%llu 转换失败=%llu 重开=%llu 帧号断档=%llu 参数失败=%llu\n",
                        s.connected ? 1 : 0, static_cast<unsigned long long>(got - last_count),
                        frame.width, frame.height, static_cast<unsigned long long>(s.frames),
                        static_cast<unsigned long long>(s.timeouts),
                        static_cast<unsigned long long>(s.convert_failures),
                        static_cast<unsigned long long>(s.reconnects),
                        static_cast<unsigned long long>(gaps),
                        static_cast<unsigned long long>(s.param_failures));
            last_count = got;
        }
    }

    camera.Stop();
    if (save_path != nullptr && frame.seq != 0)
    {
        std::printf(SavePpm(save_path, frame) ? "已保存 %s\n" : "保存失败 %s\n", save_path);
    }
    return 0;
}
