/*
 * 相机联调程序：只取图，不连下位机
 * 用法：camera_demo [秒数=10] [曝光us=6000] [增益=12] [保存路径.ppm] [限帧fps=150] [节点数=4] [绑核=4-7] [--test-reset]
 * 每秒打印帧率、分辨率、转换耗时、恢复相关统计；给了保存路径则结束时存最后一帧，保存路径填 - 表示不保存
 * 限帧填 0 表示不限帧（会显式关闭相机里残留的限帧），节点数填 0 表示沿用 SDK 默认值
 * 绑核写法：4-7 或 4,6 或 4-5,7，填 - 表示不绑核
 * --test-reset 可放在任意位置：运行到第 2 秒主动请求一次第 2 级交接复位，用于验证交接流程与恢复耗时
 *
 * 退出码：0 正常；1 参数错误；2 守护线程置位 fatal；3 指定了 --test-reset 但复位次数仍为 0
 * fatal 时不调用 Stop：取像线程卡在 SDK 调用里，join 会一直阻塞，只能直接结束进程，由上层（systemd）拉起
 */

/* Includes ---------------------------------------------------------------------- */
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

#include "io/hik_camera.hpp"

/* 解析绑核列表，支持逗号分隔与连续区间；遇到无法解析的内容就停止，所以 - 得到空列表（不绑核） */
static std::vector<int> ParseCpuList(const char *text)
{
    std::vector<int> cpus;
    const char *p = text;
    while (*p != '\0')
    {
        char *end = nullptr;
        const long first = std::strtol(p, &end, 10);
        if (end == p)
        {
            break;
        }
        long last = first;
        if (*end == '-')
        {
            p = end + 1;
            last = std::strtol(p, &end, 10);
            if (end == p)
            {
                break;
            }
        }
        for (long cpu = first; cpu <= last && cpu < 1024; cpu++)
        {
            cpus.push_back(static_cast<int>(cpu));
        }
        p = end;
        if (*p == ',')
        {
            p++;
        }
    }
    return cpus;
}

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

/* 取像线程状态的中文名，用于日志 */
static const char *StateName(vision::CaptureState state)
{
    switch (state)
    {
    case vision::CaptureState::Stopped:
        return "停止";
    case vision::CaptureState::Opening:
        return "打开中";
    case vision::CaptureState::Grabbing:
        return "取帧";
    case vision::CaptureState::Reopening:
        return "等重开";
    case vision::CaptureState::WaitReset:
        return "等复位";
    }
    return "未知";
}

/* 时长转秒 */
static double Sec(std::chrono::steady_clock::duration d)
{
    return std::chrono::duration<double>(d).count();
}

/* 时长转毫秒 */
static double Ms(std::chrono::steady_clock::duration d)
{
    return std::chrono::duration<double, std::milli>(d).count();
}

int main(int argc, char **argv)
{
    /* 行缓冲：经管道过滤时输出能及时出现，并与相机模块写到 stderr 的日志大致保持先后顺序 */
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    /* 先挑出开关参数，剩下的按位置解析，保持原有位置参数用法不变 */
    bool test_reset = false;
    std::vector<const char *> args;
    for (int i = 1; i < argc; i++)
    {
        if (std::strcmp(argv[i], "--test-reset") == 0)
        {
            test_reset = true;
            continue;
        }
        if (std::strncmp(argv[i], "--", 2) == 0)
        {
            std::fprintf(stderr, "未知参数 %s\n", argv[i]);
            return 1;
        }
        args.push_back(argv[i]);
    }
    const size_t n = args.size();

    const int seconds = (n > 0) ? std::atoi(args[0]) : 10;
    vision::HikCameraConfig config;
    if (n > 1)
    {
        config.exposure_us = std::atof(args[1]);
    }
    if (n > 2)
    {
        config.gain = std::atof(args[2]);
    }
    const char *save_path = (n > 3 && args[3][0] != '-') ? args[3] : nullptr;
    if (n > 4)
    {
        config.frame_rate = std::atof(args[4]);
    }
    if (n > 5)
    {
        config.image_node_num = static_cast<unsigned int>(std::atoi(args[5]));
    }
    if (n > 6)
    {
        config.cpu_affinity = ParseCpuList(args[6]);
    }
    if (test_reset && seconds < 5)
    {
        std::fprintf(stderr, "[demo] 提示：测试复位在第 2 秒触发，运行少于 5 秒可能看不到恢复\n");
    }

    vision::HikCamera camera(config);
    const auto start = std::chrono::steady_clock::now();
    camera.Start();

    vision::CameraFrame frame;
    uint64_t last_seq = 0;
    uint64_t last_count = 0;
    uint64_t gaps = 0;             /* 相机帧号不连续的次数；复位重开后帧号可能从头计，会多算 1 次 */
    uint32_t last_frame_num = 0;
    bool have_frame_num = false;
    uint64_t got = 0;
    uint64_t last_cvt_count = 0;   /* 上一秒的转换次数，用于算本秒平均耗时 */
    double last_cvt_total = 0.0;   /* 上一秒的转换累计耗时 */

    std::chrono::steady_clock::time_point last_rx{};  /* 上一帧的接收时刻 */
    bool have_rx = false;
    double max_interval_ms = 0.0;  /* 相邻两帧接收时刻的最大间隔，复位后的恢复耗时看这个值 */

    bool reset_sent = false;
    vision::CaptureState last_state = vision::CaptureState::Stopped;
    auto next_poll = start;
    auto next_report = start + std::chrono::seconds(1);
    const auto reset_time = start + std::chrono::seconds(2);
    const auto end_time = start + std::chrono::seconds(seconds);

    while (std::chrono::steady_clock::now() < end_time)
    {
        const auto now = std::chrono::steady_clock::now();

        if (test_reset && !reset_sent && now >= reset_time)
        {
            camera.RequestReset();
            reset_sent = true;
            std::printf("[demo] t=%.3fs 请求交接复位\n", Sec(now - start));
        }

        /* 每 10ms 查一次状态：打印状态变化，fatal 时立即结束进程 */
        if (now >= next_poll)
        {
            next_poll = now + std::chrono::milliseconds(10);
            const vision::CameraStats s = camera.GetStats();
            if (s.fatal)
            {
                std::printf("[demo] t=%.3fs 守护线程置位 fatal（状态=%s，距上次心跳 %.0fms），直接退出进程\n",
                            Sec(now - start), StateName(s.state), s.since_loop_beat_ms);
                std::fflush(stdout);
                std::fflush(stderr);
                std::_Exit(2);
            }
            if (s.state != last_state)
            {
                std::printf("[demo] t=%.3fs 状态 %s -> %s\n", Sec(now - start), StateName(last_state),
                            StateName(s.state));
                last_state = s.state;
            }
        }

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
            if (have_rx)
            {
                const double interval = Ms(frame.rx_time - last_rx);
                if (interval > max_interval_ms)
                {
                    max_interval_ms = interval;
                }
            }
            last_rx = frame.rx_time;
            have_rx = true;
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        if (std::chrono::steady_clock::now() >= next_report)
        {
            next_report += std::chrono::seconds(1);
            const vision::CameraStats s = camera.GetStats();
            const uint64_t cvt_n = s.convert_count - last_cvt_count;
            const double cvt_avg = cvt_n > 0 ? (s.convert_ms_total - last_cvt_total) / static_cast<double>(cvt_n) : 0.0;
            last_cvt_count = s.convert_count;
            last_cvt_total = s.convert_ms_total;
            std::printf("连接=%d 本秒取到=%llu %dx%d 转换均值=%.1fms 累计最大=%.1fms 发布=%llu 超时=%llu 转换失败=%llu "
                        "重开=%llu 帧号断档=%llu 参数失败=%llu 复位=%llu 复位失败=%llu 卡死=%llu 状态=%s "
                        "距上帧=%.0fms 最大帧间隔=%.0fms fatal=%d\n",
                        s.connected ? 1 : 0, static_cast<unsigned long long>(got - last_count),
                        frame.width, frame.height, cvt_avg, s.convert_ms_max,
                        static_cast<unsigned long long>(s.frames),
                        static_cast<unsigned long long>(s.timeouts),
                        static_cast<unsigned long long>(s.convert_failures),
                        static_cast<unsigned long long>(s.reconnects),
                        static_cast<unsigned long long>(gaps),
                        static_cast<unsigned long long>(s.param_failures),
                        static_cast<unsigned long long>(s.usb_resets),
                        static_cast<unsigned long long>(s.usb_reset_failures),
                        static_cast<unsigned long long>(s.hangs), StateName(s.state), s.since_frame_ms,
                        max_interval_ms, s.fatal ? 1 : 0);
            last_count = got;
        }
    }

    camera.Stop();
    const vision::CameraStats s = camera.GetStats();
    std::printf("[demo] 汇总：取到=%llu 发布=%llu 复位=%llu 复位失败=%llu 卡死=%llu 重开=%llu 帧号断档=%llu "
                "最大帧间隔=%.0fms\n",
                static_cast<unsigned long long>(got), static_cast<unsigned long long>(s.frames),
                static_cast<unsigned long long>(s.usb_resets),
                static_cast<unsigned long long>(s.usb_reset_failures),
                static_cast<unsigned long long>(s.hangs), static_cast<unsigned long long>(s.reconnects),
                static_cast<unsigned long long>(gaps), max_interval_ms);

    if (save_path != nullptr && frame.seq != 0)
    {
        std::printf(SavePpm(save_path, frame) ? "已保存 %s\n" : "保存失败 %s\n", save_path);
    }
    if (test_reset && s.usb_resets == 0)
    {
        std::printf("[demo] 指定了 --test-reset 但复位次数为 0，交接复位未生效\n");
        return 3;
    }
    return 0;
}
