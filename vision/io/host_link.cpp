/*
 * 链路线程实现：连接 -> 按周期下发 -> 在下一次下发时刻之前阻塞收包
 * 写失败或读到断开信号时关闭串口，间隔 reconnect_ms 后重试，不抛异常
 * 固件 200 ms 收不到有效命令就判上位机离线，所以未设置命令时也持续下发零命令保活
 */

/* Includes ---------------------------------------------------------------------- */
#include "io/host_link.hpp"

#include <algorithm>

namespace vision
{
/* Exported functions ------------------------------------------------------------ */
HostLink::HostLink(const HostLinkConfig &config) : config_(config)
{
}

HostLink::~HostLink()
{
    Stop();
}

void HostLink::Start()
{
    running_ = true;
    thread_ = std::thread(&HostLink::Run, this);
}

void HostLink::Stop()
{
    running_ = false;
    if (thread_.joinable())
    {
        thread_.join();
    }
}

void HostLink::SetCommand(const HostCommand &command)
{
    std::lock_guard<std::mutex> lock(mutex_);
    command_ = command;
    yaw_pending_ = true;
}

bool HostLink::GetLatestState(StateSample &sample) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_state_)
    {
        return false;
    }
    sample = latest_;
    return true;
}

LinkStats HostLink::GetStats() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

/* Private function -------------------------------------------------------------- */
void HostLink::Run()
{
    using Clock = std::chrono::steady_clock;
    const auto tx_period = std::chrono::milliseconds(config_.tx_period_ms);
    const auto reconnect = std::chrono::milliseconds(config_.reconnect_ms);

    uint8_t rx_buf[256];
    std::vector<Frame> frames;
    auto next_tx = Clock::now();
    auto next_open = Clock::now();

    /* 链路中断：关闭串口并安排下一次重连 */
    auto drop_link = [&]()
    {
        port_.Close();
        next_open = Clock::now() + reconnect;
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.connected = false;
        ++stats_.reconnects;
    };

    while (running_)
    {
        auto now = Clock::now();

        /* 连接阶段：串口未打开时按间隔重试，期间短睡眠以便及时响应停止 */
        if (!port_.IsOpen())
        {
            if (now < next_open)
            {
                std::this_thread::sleep_for(std::min<Clock::duration>(next_open - now, std::chrono::milliseconds(20)));
                continue;
            }
            const std::string path = ResolveDevice(config_.device);
            if (path.empty() || !port_.Open(path))
            {
                next_open = now + reconnect;
                continue;
            }
            parser_.Reset();
            next_tx = now;
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.connected = true;
            continue;
        }

        /* 下发阶段：到点发送最新命令，写失败视为链路中断 */
        if (now >= next_tx)
        {
            if (!SendCommand())
            {
                drop_link();
                continue;
            }
            next_tx += tx_period;
            if (next_tx <= now)
            {
                next_tx = now + tx_period;
            }
        }

        /* 接收阶段：阻塞到下一次下发时刻，期间到达的字节送入解析器 */
        now = Clock::now();
        int timeout_ms = static_cast<int>(std::chrono::ceil<std::chrono::milliseconds>(next_tx - now).count());
        if (timeout_ms < 0)
        {
            timeout_ms = 0;
        }
        const ssize_t n = port_.Read(rx_buf, sizeof(rx_buf), timeout_ms);
        if (n < 0)
        {
            drop_link();
            continue;
        }
        if (n > 0)
        {
            frames.clear();
            parser_.Feed(rx_buf, static_cast<size_t>(n), frames);
            Dispatch(frames);
        }
    }

    port_.Close();
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.connected = false;
}

bool HostLink::SendCommand()
{
    /* 取命令快照：yaw 是增量，重复帧会被固件累加，所以只随第一帧发出 */
    HostCommand command;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        command = command_;
        if (!yaw_pending_)
        {
            command.yaw_cdeg = 0;
        }
        yaw_pending_ = false;
    }

    uint8_t payload[kHostCommandSize];
    PackHostCommand(command, payload);
    uint8_t frame[kFrameMaxSize];
    const size_t size = EncodeFrame(kCmdHostCommand, tx_seq_++, payload, sizeof(payload), frame);
    if (!port_.WriteAll(frame, size))
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.tx_frames;
    return true;
}

void HostLink::Dispatch(const std::vector<Frame> &frames)
{
    const auto rx_time = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.parser = parser_.Stats();
    for (const Frame &frame : frames)
    {
        if (frame.cmd != kCmdMcuState)
        {
            ++stats_.rx_unknown_frames;
            continue;
        }
        McuState state{};
        if (!UnpackMcuState(frame.payload.data(), frame.payload.size(), state))
        {
            ++stats_.rx_bad_payload;
            continue;
        }
        latest_.state = state;
        latest_.rx_time = rx_time;
        has_state_ = true;
        ++stats_.rx_state_frames;
    }
}
}  // namespace vision
