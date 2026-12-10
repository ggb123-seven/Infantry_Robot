/*
 * 上下位机链路压力测试：按固定周期下发零命令，逐帧核对下位机状态帧的连续性与到达间隔
 * 与 link_demo 不同，本程序不经过 HostLink 线程，直接读串口并逐帧解析，
 * 因此不会漏掉被“最新快照”覆盖的帧，才能统计出真实的丢帧与间隔
 * 只下发全零命令（底盘待机、发射停止、云台未使能），不会驱动任何执行机构
 */

/* Includes ---------------------------------------------------------------------- */
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "io/serial_port.hpp"
#include "protocol/frame.hpp"
#include "protocol/messages.hpp"

namespace
{
/* Private define ---------------------------------------------------------------- */
using Clock = std::chrono::steady_clock;
using vision::Frame;
using vision::McuState;

constexpr size_t kBucketCount = 5;                                   /* 到达间隔直方图桶数 */
constexpr double kBucketLimitMs[kBucketCount - 1] = {12.0, 20.0, 50.0, 100.0}; /* 各桶上限，单位：ms */
constexpr int64_t kInflightTolerance = 3;                            /* 命令在途帧数容差，单位：帧 */
constexpr size_t kReadBufferSize = 1024;                             /* 单次读取缓冲，单位：字节 */

volatile std::sig_atomic_t g_stop = 0;  /* 收到退出信号的标志 */

/* Private typedef --------------------------------------------------------------- */
struct Options
{
    std::string device = "/dev/ttyACM*";  /* 串口设备路径，支持 * 通配 */
    int seconds = 60;                     /* 运行时长，单位：s，0 为一直运行 */
    int tx_period_ms = 10;                /* 命令下发周期，单位：ms */
    int report_s = 10;                    /* 区间统计打印间隔，单位：s */
    double gap_warn_ms = 30.0;            /* 到达间隔告警阈值，单位：ms */
};

/* 全程累计计数 */
struct Counters
{
    uint64_t tx_frames = 0;       /* 已下发命令帧数 */
    uint64_t tx_late = 0;         /* 下发周期被拖过一个以上周期的次数 */
    uint64_t rx_state = 0;        /* 收到的状态帧数 */
    uint64_t rx_unknown = 0;      /* 命令号不认识的帧数 */
    uint64_t rx_bad_payload = 0;  /* 载荷长度不对的帧数 */
    uint64_t seq_jumps = 0;       /* 帧头序号不连续的次数 */
    uint64_t seq_lost = 0;        /* 按帧头序号估算的丢帧数，序号只有 8 位 */
    uint64_t cnt_jumps = 0;       /* 固件 tx_frames 不连续的次数 */
    uint64_t cnt_lost = 0;        /* 按固件 tx_frames 缺口统计的丢帧数 */
    uint64_t cnt_backward = 0;    /* 固件 tx_frames 重复或倒退的次数 */
    uint64_t fw_resets = 0;       /* 检测到固件运行时间倒退的次数，视为固件复位 */
    uint64_t gap_over = 0;        /* 上位机侧到达间隔超过阈值的次数 */
    uint64_t fw_gap_over = 0;     /* 固件上报间隔超过阈值的次数 */
    double gap_max_ms = 0.0;      /* 上位机侧最大到达间隔，单位：ms */
    uint32_t fw_gap_max_ms = 0;   /* 固件时间戳之间的最大间隔，单位：ms */
    uint64_t hist[kBucketCount] = {};  /* 到达间隔直方图 */
};

/* 跨帧跟踪状态 */
struct Tracker
{
    bool have_prev = false;            /* 是否已有上一帧 */
    uint8_t prev_seq = 0;              /* 上一帧的帧头序号 */
    uint32_t prev_cnt = 0;             /* 上一帧的固件 tx_frames */
    uint32_t prev_tick = 0;            /* 上一帧的固件运行时间，单位：ms */
    Clock::time_point prev_arrival{};  /* 上一帧的到达时刻 */

    bool have_first = false;           /* 是否已记录基准帧 */
    McuState first{};                  /* 基准状态帧，固件复位后重新取 */
    uint64_t tx_at_first = 0;          /* 收到基准帧时上位机已下发的帧数 */
    McuState last{};                   /* 最近一帧状态 */
    uint64_t tx_at_last = 0;           /* 收到最近帧时上位机已下发的帧数 */

    uint64_t iv_state = 0;             /* 本区间状态帧数 */
    uint64_t iv_seq_jumps = 0;         /* 本区间序号跳变次数 */
    uint64_t iv_cnt_lost = 0;          /* 本区间 tx_frames 缺口帧数 */
    double iv_gap_max_ms = 0.0;        /* 本区间最大到达间隔，单位：ms */
};

/* Private function -------------------------------------------------------------- */
void OnSignal(int)
{
    g_stop = 1;
}

unsigned long long U(uint64_t value)
{
    return static_cast<unsigned long long>(value);
}

double MsBetween(Clock::time_point from, Clock::time_point to)
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

bool ParseArgs(int argc, char **argv, Options &opt)
{
    for (int i = 1; i < argc; ++i)
    {
        const bool has_value = (i + 1 < argc);
        if (std::strcmp(argv[i], "--device") == 0 && has_value)
        {
            opt.device = argv[++i];
        }
        else if (std::strcmp(argv[i], "--seconds") == 0 && has_value)
        {
            opt.seconds = std::atoi(argv[++i]);
        }
        else if (std::strcmp(argv[i], "--tx-period-ms") == 0 && has_value)
        {
            opt.tx_period_ms = std::atoi(argv[++i]);
        }
        else if (std::strcmp(argv[i], "--report-s") == 0 && has_value)
        {
            opt.report_s = std::atoi(argv[++i]);
        }
        else if (std::strcmp(argv[i], "--gap-warn-ms") == 0 && has_value)
        {
            opt.gap_warn_ms = std::atof(argv[++i]);
        }
        else
        {
            return false;
        }
    }
    return opt.seconds >= 0 && opt.tx_period_ms >= 1 && opt.report_s >= 1 && opt.gap_warn_ms > 0.0;
}

/* 处理一帧状态：核对序号、固件计数与到达间隔 */
void OnState(const Frame &frame, const McuState &state, Clock::time_point arrival, const Options &opt, Counters &c,
             Tracker &t)
{
    ++c.rx_state;
    ++t.iv_state;

    /* 固件运行时间倒退说明固件复位过，之前的基准全部作废 */
    const bool reset = t.have_prev && state.tick_ms < t.prev_tick;
    if (reset)
    {
        ++c.fw_resets;
        t.have_first = false;
    }
    else if (t.have_prev)
    {
        /* 帧头序号：8 位回绕，按模 256 估算丢帧数 */
        const uint8_t expect_seq = static_cast<uint8_t>(t.prev_seq + 1U);
        if (frame.seq != expect_seq)
        {
            ++c.seq_jumps;
            ++t.iv_seq_jumps;
            c.seq_lost += static_cast<uint8_t>(frame.seq - expect_seq);
        }

        /* 固件 tx_frames：32 位，在打包时累加，缺口即固件打包后没能送到上位机的帧 */
        const uint32_t expect_cnt = t.prev_cnt + 1U;
        if (state.tx_frames != expect_cnt)
        {
            ++c.cnt_jumps;
            if (state.tx_frames > expect_cnt)
            {
                const uint32_t lost = state.tx_frames - expect_cnt;
                c.cnt_lost += lost;
                t.iv_cnt_lost += lost;
            }
            else
            {
                ++c.cnt_backward;
            }
        }

        /* 固件时间戳间隔：反映固件上报周期本身有没有被拖长，与 USB 和上位机调度无关 */
        const uint32_t fw_gap = state.tick_ms - t.prev_tick;
        c.fw_gap_max_ms = std::max(c.fw_gap_max_ms, fw_gap);
        if (static_cast<double>(fw_gap) > opt.gap_warn_ms)
        {
            ++c.fw_gap_over;
        }

        /* 上位机侧到达间隔：同一次读取里的多帧间隔接近 0，关注最大值即可 */
        const double gap_ms = MsBetween(t.prev_arrival, arrival);
        c.gap_max_ms = std::max(c.gap_max_ms, gap_ms);
        t.iv_gap_max_ms = std::max(t.iv_gap_max_ms, gap_ms);
        if (gap_ms > opt.gap_warn_ms)
        {
            ++c.gap_over;
        }
        size_t bucket = 0;
        while (bucket < kBucketCount - 1 && gap_ms > kBucketLimitMs[bucket])
        {
            ++bucket;
        }
        ++c.hist[bucket];
    }

    if (!t.have_first)
    {
        t.first = state;
        t.tx_at_first = c.tx_frames;
        t.have_first = true;
    }
    t.last = state;
    t.tx_at_last = c.tx_frames;

    t.have_prev = true;
    t.prev_seq = frame.seq;
    t.prev_cnt = state.tx_frames;
    t.prev_tick = state.tick_ms;
    t.prev_arrival = arrival;
}

/* 打印一行区间统计，并清零区间计数 */
void PrintInterval(long long elapsed_s, const Counters &c, Tracker &t)
{
    if (t.have_prev)
    {
        std::printf("[%llds] tx=%llu 状态帧=%llu(+%llu) 序号跳变=%llu(+%llu) 计数缺口=%llu(+%llu) "
                    "区间最大到达间隔=%.1fms 固件rx错=%u\n",
                    elapsed_s, U(c.tx_frames), U(c.rx_state), U(t.iv_state), U(c.seq_jumps), U(t.iv_seq_jumps),
                    U(c.cnt_lost), U(t.iv_cnt_lost), t.iv_gap_max_ms, t.last.rx_errors);
    }
    else
    {
        std::printf("[%llds] tx=%llu 尚未收到状态帧\n", elapsed_s, U(c.tx_frames));
    }
    std::fflush(stdout);
    t.iv_state = 0;
    t.iv_seq_jumps = 0;
    t.iv_cnt_lost = 0;
    t.iv_gap_max_ms = 0.0;
}

/* 打印总结与判定，返回进程退出码：0 通过，1 未通过 */
int PrintSummary(double elapsed_s, bool link_lost, const Options &opt, const Counters &c, const Tracker &t,
                 const vision::ParserStats &parser)
{
    const int64_t sent = static_cast<int64_t>(t.tx_at_last - t.tx_at_first);
    const int64_t received = static_cast<int64_t>(static_cast<uint32_t>(t.last.rx_frames - t.first.rx_frames));
    const int64_t cmd_diff = sent - received;
    const uint32_t fw_err_delta = t.last.rx_errors - t.first.rx_errors;
    const double fps = (elapsed_s > 0.0) ? static_cast<double>(c.rx_state) / elapsed_s : 0.0;

    std::printf("\n========== 压力测试总结 ==========\n");
    std::printf("运行 %.1f s，下发周期 %d ms，设备 %s\n", elapsed_s, opt.tx_period_ms, opt.device.c_str());
    std::printf("上位机下发命令帧 %llu（周期被拖过 %llu 次）\n", U(c.tx_frames), U(c.tx_late));
    std::printf("收到状态帧 %llu，平均 %.1f 帧/s\n", U(c.rx_state), fps);
    std::printf("状态帧丢失：按帧头序号 %llu 帧（跳变 %llu 次），按固件 tx_frames %llu 帧（跳变 %llu 次，倒退或重复 %llu 次）\n",
                U(c.seq_lost), U(c.seq_jumps), U(c.cnt_lost), U(c.cnt_jumps), U(c.cnt_backward));
    std::printf("命令帧丢失估算：上位机下发 %lld，固件新增接收 %lld，差 %lld（容差 %lld，在途帧属正常）\n",
                static_cast<long long>(sent), static_cast<long long>(received), static_cast<long long>(cmd_diff),
                static_cast<long long>(kInflightTolerance));
    std::printf("固件 rx错 增量 %u（起始 %u，结束 %u）\n", fw_err_delta, t.first.rx_errors, t.last.rx_errors);
    std::printf("固件复位次数 %llu\n", U(c.fw_resets));
    std::printf("上位机解析：丢字节=%llu len错=%llu crc8错=%llu crc16错=%llu 未知帧=%llu 载荷错=%llu\n",
                U(parser.dropped_bytes), U(parser.len_errors), U(parser.crc8_errors), U(parser.crc16_errors),
                U(c.rx_unknown), U(c.rx_bad_payload));
    std::printf("到达间隔：上位机侧最大 %.1f ms，固件时间戳最大间隔 %u ms，阈值 %.0f ms\n", c.gap_max_ms, c.fw_gap_max_ms,
                opt.gap_warn_ms);
    std::printf("到达间隔直方图（ms）：<=%.0f:%llu  <=%.0f:%llu  <=%.0f:%llu  <=%.0f:%llu  >%.0f:%llu\n",
                kBucketLimitMs[0], U(c.hist[0]), kBucketLimitMs[1], U(c.hist[1]), kBucketLimitMs[2], U(c.hist[2]),
                kBucketLimitMs[3], U(c.hist[3]), kBucketLimitMs[3], U(c.hist[4]));

    /* 判定项：全部满足才算通过，到达间隔超阈只作为提示 */
    const bool ok_link = !link_lost;
    const bool ok_rx = c.rx_state > 0;
    const bool ok_loss = c.seq_lost == 0 && c.cnt_lost == 0 && c.cnt_backward == 0;
    const bool ok_reset = c.fw_resets == 0;
    const bool ok_parse = parser.dropped_bytes == 0 && parser.len_errors == 0 && parser.crc8_errors == 0 &&
                          parser.crc16_errors == 0 && c.rx_unknown == 0 && c.rx_bad_payload == 0;
    const bool ok_fw_err = fw_err_delta == 0;
    const bool ok_cmd = cmd_diff <= kInflightTolerance && cmd_diff >= -kInflightTolerance;

    std::printf("\n判定：\n");
    std::printf("  串口全程未断开          %s\n", ok_link ? "通过" : "失败");
    std::printf("  收到状态帧              %s\n", ok_rx ? "通过" : "失败");
    std::printf("  状态帧无丢失            %s\n", ok_loss ? "通过" : "失败");
    std::printf("  固件未复位              %s\n", ok_reset ? "通过" : "失败");
    std::printf("  上位机解析零错误        %s\n", ok_parse ? "通过" : "失败");
    std::printf("  固件 rx错 无增长        %s\n", ok_fw_err ? "通过" : "失败");
    std::printf("  命令帧无丢失            %s\n", ok_cmd ? "通过" : "失败");
    if (c.gap_over > 0 || c.fw_gap_over > 0)
    {
        std::printf("  提示：到达间隔超阈 上位机侧 %llu 次，固件侧 %llu 次\n", U(c.gap_over), U(c.fw_gap_over));
    }

    const bool pass = ok_link && ok_rx && ok_loss && ok_reset && ok_parse && ok_fw_err && ok_cmd;
    std::printf("\n结论：%s\n", pass ? "通过" : "未通过");
    return pass ? 0 : 1;
}
}  // namespace

/* Exported functions ------------------------------------------------------------ */
int main(int argc, char **argv)
{
    Options opt;
    if (!ParseArgs(argc, argv, opt))
    {
        std::fprintf(stderr,
                     "用法: %s [--device 路径或通配] [--seconds 运行秒数，0 为一直运行，默认 60] "
                     "[--tx-period-ms 下发周期，默认 10] [--report-s 打印间隔，默认 10] "
                     "[--gap-warn-ms 到达间隔告警阈值，默认 30]\n",
                     argv[0]);
        return 2;
    }

    std::signal(SIGINT, OnSignal);
    std::signal(SIGTERM, OnSignal);

    vision::SerialPort port;
    const std::string path = vision::ResolveDevice(opt.device);
    if (path.empty() || !port.Open(path))
    {
        std::fprintf(stderr, "打开串口失败: %s\n", opt.device.c_str());
        return 2;
    }

    /* 命令载荷固定为全零：底盘待机、发射停止、云台未使能 */
    uint8_t payload[vision::kHostCommandSize];
    vision::PackHostCommand(vision::HostCommand{}, payload);

    vision::FrameParser parser;
    std::vector<Frame> frames;
    uint8_t rx_buf[kReadBufferSize];
    uint8_t tx_seq = 0;
    Counters counters;
    Tracker tracker;
    bool link_lost = false;

    const auto period = std::chrono::milliseconds(opt.tx_period_ms);
    const auto begin = Clock::now();
    const auto end = (opt.seconds > 0) ? begin + std::chrono::seconds(opt.seconds) : Clock::time_point::max();
    auto next_tx = begin;
    auto next_report = begin + std::chrono::seconds(opt.report_s);
    std::printf("压力测试启动，设备 %s，下发周期 %d ms，时长 %d s\n", path.c_str(), opt.tx_period_ms, opt.seconds);
    std::fflush(stdout);

    while (g_stop == 0)
    {
        auto now = Clock::now();
        if (now >= end)
        {
            break;
        }

        /* 下发阶段：到点发送一帧零命令，写失败视为链路中断 */
        if (now >= next_tx)
        {
            uint8_t frame_buf[vision::kFrameMaxSize];
            const size_t size =
                vision::EncodeFrame(vision::kCmdHostCommand, tx_seq++, payload, sizeof(payload), frame_buf);
            if (!port.WriteAll(frame_buf, size))
            {
                link_lost = true;
                break;
            }
            ++counters.tx_frames;
            next_tx += period;
            if (next_tx <= now)
            {
                ++counters.tx_late;
                next_tx = now + period;
            }
        }

        /* 接收阶段：阻塞到下一次下发或结束时刻，读到的字节逐帧解析 */
        now = Clock::now();
        const auto wake = std::min(next_tx, end);
        const int timeout_ms =
            (wake > now) ? static_cast<int>(std::chrono::ceil<std::chrono::milliseconds>(wake - now).count()) : 0;
        const ssize_t n = port.Read(rx_buf, sizeof(rx_buf), timeout_ms);
        if (n < 0)
        {
            link_lost = true;
            break;
        }
        if (n > 0)
        {
            const auto arrival = Clock::now();
            frames.clear();
            parser.Feed(rx_buf, static_cast<size_t>(n), frames);
            for (const Frame &frame : frames)
            {
                if (frame.cmd != vision::kCmdMcuState)
                {
                    ++counters.rx_unknown;
                    continue;
                }
                McuState state{};
                if (!vision::UnpackMcuState(frame.payload.data(), frame.payload.size(), state))
                {
                    ++counters.rx_bad_payload;
                    continue;
                }
                OnState(frame, state, arrival, opt, counters, tracker);
            }
        }

        /* 区间统计 */
        if (Clock::now() >= next_report)
        {
            const long long elapsed = static_cast<long long>(MsBetween(begin, Clock::now()) / 1000.0 + 0.5);
            PrintInterval(elapsed, counters, tracker);
            next_report += std::chrono::seconds(opt.report_s);
        }
    }

    if (link_lost)
    {
        std::printf("串口读写出错，链路中断，提前结束\n");
    }
    const double elapsed_s = MsBetween(begin, Clock::now()) / 1000.0;
    port.Close();
    return PrintSummary(elapsed_s, link_lost, opt, counters, tracker, parser.Stats());
}
