/*
 * 上下位机链路联调程序：以固定周期下发零命令保活，每秒打印链路统计与下位机状态
 * 只用于确认链路通畅，不下发任何运动指令
 */

/* Includes ---------------------------------------------------------------------- */
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "io/host_link.hpp"

/* Private function -------------------------------------------------------------- */
namespace
{
volatile std::sig_atomic_t g_stop = 0;  /* 收到退出信号的标志 */

void OnSignal(int)
{
    g_stop = 1;
}

unsigned long long U(uint64_t value)
{
    return static_cast<unsigned long long>(value);
}
}  // namespace

/* Exported functions ------------------------------------------------------------ */
int main(int argc, char **argv)
{
    /* 解析参数 */
    vision::HostLinkConfig config;
    int seconds = 0;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--device") == 0 && i + 1 < argc)
        {
            config.device = argv[++i];
        }
        else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc)
        {
            seconds = std::atoi(argv[++i]);
        }
        else
        {
            std::fprintf(stderr, "用法: %s [--device 路径或通配] [--seconds 运行秒数，0 为一直运行]\n", argv[0]);
            return 1;
        }
    }

    /* 启动链路，命令全零，云台使能位为 0 */
    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);
    vision::HostLink link(config);
    link.SetCommand(vision::HostCommand{});
    link.Start();
    std::printf("链路启动，设备 %s，下发周期 %d ms\n", config.device.c_str(), config.tx_period_ms);

    /* 每秒打印一次统计 */
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    uint64_t last_rx_state = 0;
    while (g_stop == 0)
    {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        const long long elapsed = std::chrono::duration_cast<std::chrono::seconds>(Clock::now() - begin).count();

        const vision::LinkStats stats = link.GetStats();
        std::printf("[%llds] 串口=%s tx=%llu 状态帧=%llu(+%llu/s) 未知帧=%llu 载荷错=%llu 重连=%llu\n", elapsed,
                    stats.connected ? "已连接" : "未连接", U(stats.tx_frames), U(stats.rx_state_frames),
                    U(stats.rx_state_frames - last_rx_state), U(stats.rx_unknown_frames), U(stats.rx_bad_payload),
                    U(stats.reconnects));
        std::printf("        解析 丢字节=%llu len错=%llu crc8错=%llu crc16错=%llu\n", U(stats.parser.dropped_bytes),
                    U(stats.parser.len_errors), U(stats.parser.crc8_errors), U(stats.parser.crc16_errors));
        last_rx_state = stats.rx_state_frames;

        vision::StateSample sample{};
        if (link.GetLatestState(sample))
        {
            const vision::McuState &s = sample.state;
            const long long age_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - sample.rx_time).count();
            std::printf("        固件 tick=%u status=0x%X(初始化=%d 上位机在线=%d 遥测缺失=%d) rx=%u rx错=%u seq=%u 状态龄=%lldms\n",
                        s.tick_ms, s.status_bits, (s.status_bits & vision::kStatusInitDone) != 0,
                        (s.status_bits & vision::kStatusHostOnline) != 0,
                        (s.status_bits & vision::kStatusTelemetryMissing) != 0, s.rx_frames, s.rx_errors,
                        static_cast<unsigned>(s.last_rx_seq), age_ms);
        }

        if (seconds > 0 && elapsed >= seconds)
        {
            break;
        }
    }

    link.Stop();
    return 0;
}
