/*
 * 上下位机链路：一个后台线程负责串口收发、帧解析、断线重连
 * 数据流：SetCommand 写入最新命令 -> 线程按固定周期编码下发；串口字节 -> 解析器 -> 最新状态快照
 * 控制与识别线程只通过 SetCommand、GetLatestState 与本模块交互，不直接碰串口
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "io/serial_port.hpp"
#include "protocol/frame.hpp"
#include "protocol/messages.hpp"

namespace vision
{
struct HostLinkConfig
{
    std::string device = "/dev/ttyACM*";  /* 串口设备路径，支持 * 通配 */
    int tx_period_ms = 10;                /* 命令下发周期，单位：ms */
    int reconnect_ms = 500;               /* 断线后的重连间隔，单位：ms */
};

struct StateSample
{
    McuState state;                                 /* 下位机状态 */
    std::chrono::steady_clock::time_point rx_time;  /* 上位机收到该帧的时刻 */
};

struct LinkStats
{
    bool connected;               /* 串口当前是否已打开 */
    uint64_t tx_frames;           /* 已下发命令帧数 */
    uint64_t rx_state_frames;     /* 已接收状态帧数 */
    uint64_t rx_unknown_frames;   /* 命令号未知的帧数 */
    uint64_t rx_bad_payload;      /* 载荷长度不符的状态帧数 */
    uint64_t reconnects;          /* 链路中断次数 */
    ParserStats parser;           /* 帧解析统计 */
};

class HostLink
{
public:
    explicit HostLink(const HostLinkConfig &config);
    ~HostLink();
    HostLink(const HostLink &) = delete;
    HostLink &operator=(const HostLink &) = delete;

    /**
     * @brief 启动链路线程，只能调用一次
     *
     * @return 无返回值
     */
    void Start();

    /**
     * @brief 停止链路线程并关闭串口
     *
     * @return 无返回值
     */
    void Stop();

    /**
     * @brief 更新待下发命令，其中 yaw 增量只随下一帧发出一次
     *
     * @param command 最新命令
     * @return 无返回值
     */
    void SetCommand(const HostCommand &command);

    /**
     * @brief 取最近一次收到的下位机状态
     *
     * @param sample 输出状态快照
     * @return bool 至少收到过一帧状态返回 true
     */
    bool GetLatestState(StateSample &sample) const;

    /**
     * @brief 取链路统计快照
     *
     * @return LinkStats 统计快照
     */
    LinkStats GetStats() const;

private:
    void Run();
    bool SendCommand();
    void Dispatch(const std::vector<Frame> &frames);

    HostLinkConfig config_;        /* 链路配置 */
    SerialPort port_;              /* 串口，仅链路线程使用 */
    FrameParser parser_;           /* 帧解析器，仅链路线程使用 */
    std::thread thread_;           /* 链路线程 */
    std::atomic<bool> running_{false};  /* 线程运行标志 */
    uint8_t tx_seq_ = 0;           /* 下发帧序号，仅链路线程使用 */

    mutable std::mutex mutex_;     /* 保护下列跨线程数据 */
    HostCommand command_{};        /* 待下发命令 */
    bool yaw_pending_ = false;     /* yaw 增量是否尚未发出 */
    bool has_state_ = false;       /* 是否收到过状态帧 */
    StateSample latest_{};         /* 最近一次状态快照 */
    LinkStats stats_{};            /* 链路统计 */
};
}  // namespace vision
