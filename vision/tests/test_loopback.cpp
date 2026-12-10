/*
 * 链路软件回环测试：用 Linux 伪终端（pty）模拟下位机，不需要真实硬件
 * 假下位机按固件协议收命令帧、回 0x7F02 状态帧，并按固件 200 ms 规则判定上位机是否在线
 * 假下位机的状态帧字节由本文件独立打包，不调用被测的解包代码，避免自己验证自己
 * 覆盖：设备未出现、命令与状态往返、yaw 增量只发一次、保活、断线重连、噪声与坏帧容错
 * 只能在 Linux 下编译运行
 */

/* Includes ---------------------------------------------------------------------- */
#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "io/host_link.hpp"
#include "protocol/frame.hpp"
#include "protocol/messages.hpp"

#define CHECK(cond)                                                        \
    do                                                                     \
    {                                                                      \
        if (!(cond))                                                       \
        {                                                                  \
            std::fprintf(stderr, "失败 %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

/* Private define ---------------------------------------------------------------- */
namespace
{
using Clock = std::chrono::steady_clock;

int g_failures = 0;                          /* 失败断言计数 */
constexpr int kHostTimeoutMs = 200;          /* 固件判定上位机离线的超时，单位：ms */
constexpr int kStatePeriodMs = 10;           /* 假下位机状态帧周期，单位：ms */
constexpr int kMaxCommandGapMs = 100;        /* 相邻命令帧的最大允许间隔，单位：ms，设计周期为 10 ms */
constexpr uint16_t kCmdUnknown = 0x7FFF;     /* 用于构造未知命令号的帧 */

/* 假下位机收到的一条命令 */
struct RxCommand
{
    uint8_t seq;
    int16_t vx;
    int16_t vy;
    int16_t wz;
    int16_t yaw;
    int16_t pitch;
    uint8_t chassis_mode;
    uint8_t fire_mode;
    uint8_t flags;
    uint8_t reserved;
    Clock::time_point time;
};

void PutU16(uint8_t *p, uint16_t value)
{
    p[0] = static_cast<uint8_t>(value & 0xFF);
    p[1] = static_cast<uint8_t>(value >> 8);
}

void PutU32(uint8_t *p, uint32_t value)
{
    p[0] = static_cast<uint8_t>(value & 0xFF);
    p[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    p[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
    p[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

int16_t ReadI16(const uint8_t *p)
{
    return static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8)));
}

bool WaitFor(const std::function<bool()> &predicate, int timeout_ms)
{
    const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
    while (Clock::now() < deadline)
    {
        if (predicate())
        {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return predicate();
}

/* 固定路径的符号链接，指向当前假下位机的从端设备，换指向就等于换了一块板子 */
class LinkPath
{
public:
    LinkPath() : path_("/tmp/vision_loopback_" + std::to_string(::getpid()) + ".tty")
    {
        ::unlink(path_.c_str());
    }

    ~LinkPath()
    {
        ::unlink(path_.c_str());
    }

    const std::string &Path() const
    {
        return path_;
    }

    bool Retarget(const std::string &target)
    {
        /* 先建临时链接再改名，保证链路线程看到的路径要么旧要么新 */
        const std::string temp = path_ + ".new";
        ::unlink(temp.c_str());
        if (::symlink(target.c_str(), temp.c_str()) != 0)
        {
            return false;
        }
        return ::rename(temp.c_str(), path_.c_str()) == 0;
    }

private:
    std::string path_;
};

/* 假下位机：持有伪终端主端，析构时关闭主端，等价于拔掉 USB 线 */
class FakeMcu
{
public:
    explicit FakeMcu(LinkPath &link)
    {
        master_ = ::posix_openpt(O_RDWR | O_NOCTTY);
        if (master_ < 0)
        {
            return;
        }
        char slave[128] = {0};
        if (::grantpt(master_) != 0 || ::unlockpt(master_) != 0 || ::ptsname_r(master_, slave, sizeof(slave)) != 0)
        {
            ::close(master_);
            master_ = -1;
            return;
        }

        /* 主端原始模式并设为非阻塞，避免行规程改写字节 */
        termios tio{};
        if (::tcgetattr(master_, &tio) == 0)
        {
            ::cfmakeraw(&tio);
            ::tcsetattr(master_, TCSANOW, &tio);
        }
        ::fcntl(master_, F_SETFL, ::fcntl(master_, F_GETFL) | O_NONBLOCK);

        if (!link.Retarget(slave))
        {
            ::close(master_);
            master_ = -1;
            return;
        }
        start_ = Clock::now();
        running_ = true;
        thread_ = std::thread(&FakeMcu::Run, this);
    }

    ~FakeMcu()
    {
        running_ = false;
        if (thread_.joinable())
        {
            thread_.join();
        }
        if (master_ >= 0)
        {
            ::close(master_);
        }
    }

    FakeMcu(const FakeMcu &) = delete;
    FakeMcu &operator=(const FakeMcu &) = delete;

    bool Ok() const
    {
        return master_ >= 0;
    }

    /* 排队一段原始字节，由工作线程在下一个周期原样写出，用来注入噪声与坏帧 */
    void Inject(const std::vector<uint8_t> &bytes)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.insert(pending_.end(), bytes.begin(), bytes.end());
    }

    std::vector<RxCommand> Commands() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return commands_;
    }

    void ClearCommands()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        commands_.clear();
    }

    /* 按固件规则：最近 200 ms 内收到过有效命令才算上位机在线 */
    bool HostOnline() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return has_command_ && (Clock::now() - last_command_) < std::chrono::milliseconds(kHostTimeoutMs);
    }

private:
    void Run()
    {
        auto next_tx = Clock::now();
        while (running_)
        {
            pollfd pfd{};
            pfd.fd = master_;
            pfd.events = POLLIN;
            const int ret = ::poll(&pfd, 1, 2);
            if (ret > 0 && (pfd.revents & POLLIN) != 0)
            {
                uint8_t buf[256];
                const ssize_t n = ::read(master_, buf, sizeof(buf));
                if (n > 0)
                {
                    OnBytes(buf, static_cast<size_t>(n));
                }
            }
            else if (ret > 0)
            {
                /* 从端尚未打开或已关闭时只有挂断事件，短睡眠避免空转 */
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }

            const auto now = Clock::now();
            if (now >= next_tx)
            {
                next_tx += std::chrono::milliseconds(kStatePeriodMs);
                if (next_tx <= now)
                {
                    next_tx = now + std::chrono::milliseconds(kStatePeriodMs);
                }
                FlushInjected();
                SendState(now);
            }
        }
    }

    void OnBytes(const uint8_t *data, size_t len)
    {
        std::vector<vision::Frame> frames;
        parser_.Feed(data, len, frames);
        const auto now = Clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        for (const vision::Frame &frame : frames)
        {
            if (frame.cmd != vision::kCmdHostCommand || frame.payload.size() != vision::kHostCommandSize)
            {
                ++rx_errors_;
                continue;
            }
            const uint8_t *p = frame.payload.data();
            RxCommand command{};
            command.seq = frame.seq;
            command.vx = ReadI16(p + 0);
            command.vy = ReadI16(p + 2);
            command.wz = ReadI16(p + 4);
            command.yaw = ReadI16(p + 6);
            command.pitch = ReadI16(p + 8);
            command.chassis_mode = p[10];
            command.fire_mode = p[11];
            command.flags = p[12];
            command.reserved = p[13];
            command.time = now;
            commands_.push_back(command);
            ++rx_frames_;
            last_rx_seq_ = frame.seq;
            last_command_ = now;
            has_command_ = true;
        }
    }

    void FlushInjected()
    {
        std::vector<uint8_t> bytes;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            bytes.swap(pending_);
        }
        if (!bytes.empty())
        {
            WriteMaster(bytes.data(), bytes.size());
        }
    }

    void SendState(Clock::time_point now)
    {
        uint8_t payload[vision::kMcuStateSize] = {0};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool online = has_command_ && (now - last_command_) < std::chrono::milliseconds(kHostTimeoutMs);
            uint32_t status = vision::kStatusInitDone;
            if (online)
            {
                status |= vision::kStatusHostOnline;
            }
            const auto tick = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_).count();
            const vision::ParserStats &stats = parser_.Stats();
            PutU32(payload + 0, static_cast<uint32_t>(tick));
            PutU32(payload + 4, status);
            PutU16(payload + 8, last_rx_seq_);
            PutU32(payload + 10, rx_frames_);
            PutU32(payload + 14, static_cast<uint32_t>(rx_errors_ + stats.crc8_errors + stats.crc16_errors));
            PutU32(payload + 18, tx_frames_);
        }
        /* 遥测给固定值，上位机侧据此核对字节偏移：四元数、云台角、四轮转速 */
        PutU16(payload + 22, 10000);
        PutU16(payload + 30, 1234);
        PutU16(payload + 32, static_cast<uint16_t>(-4321));
        PutU16(payload + 34, 100);
        PutU16(payload + 36, static_cast<uint16_t>(-100));
        PutU16(payload + 38, 200);
        PutU16(payload + 40, static_cast<uint16_t>(-200));

        uint8_t frame[vision::kFrameMaxSize];
        const size_t size = vision::EncodeFrame(vision::kCmdMcuState, tx_seq_++, payload, sizeof(payload), frame);
        WriteMaster(frame, size);
        ++tx_frames_;
    }

    void WriteMaster(const uint8_t *data, size_t len)
    {
        size_t sent = 0;
        while (sent < len)
        {
            const ssize_t n = ::write(master_, data + sent, len - sent);
            if (n <= 0)
            {
                return; /* 缓冲区满或从端已断开，丢弃剩余字节，与真实 USB 断线表现一致 */
            }
            sent += static_cast<size_t>(n);
        }
    }

    int master_ = -1;                    /* 伪终端主端 */
    std::thread thread_;                 /* 工作线程 */
    std::atomic<bool> running_{false};   /* 线程运行标志 */
    Clock::time_point start_;            /* 模拟上电时刻，用于 tick_ms */
    vision::FrameParser parser_;         /* 命令帧解析器，仅工作线程使用 */
    uint8_t tx_seq_ = 0;                 /* 状态帧序号，仅工作线程使用 */
    uint32_t tx_frames_ = 0;             /* 已发送状态帧数，仅工作线程使用 */

    mutable std::mutex mutex_;           /* 保护下列跨线程数据 */
    std::vector<RxCommand> commands_;    /* 已收到的命令 */
    std::vector<uint8_t> pending_;       /* 待注入的原始字节 */
    bool has_command_ = false;           /* 是否收到过命令 */
    Clock::time_point last_command_;     /* 最近一次收到命令的时刻 */
    uint32_t rx_frames_ = 0;             /* 已接收有效命令帧数 */
    uint32_t rx_errors_ = 0;             /* 命令号或长度不符的帧数 */
    uint16_t last_rx_seq_ = 0;           /* 最近一帧命令的序号 */
};

vision::HostLinkConfig MakeConfig(const LinkPath &path)
{
    vision::HostLinkConfig config;
    config.device = path.Path();
    config.tx_period_ms = 10;
    config.reconnect_ms = 100;  /* 缩短重连间隔，加快测试 */
    return config;
}

bool SameExceptYaw(const RxCommand &rx, const vision::HostCommand &expected)
{
    return rx.vx == expected.vx_mmps && rx.vy == expected.vy_mmps && rx.wz == expected.wz_mradps &&
           rx.pitch == expected.pitch_cdeg && rx.chassis_mode == expected.chassis_mode &&
           rx.fire_mode == expected.fire_mode && rx.flags == expected.flags && rx.reserved == 0;
}

/* 设备未出现、命令与状态往返、yaw 一次性、保活、统计 */
void TestRoundTrip()
{
    std::printf("[测试] 设备未出现、命令与状态往返、yaw 一次性、保活\n");
    LinkPath path;
    vision::HostLink link(MakeConfig(path));

    vision::HostCommand command{};
    command.vx_mmps = 100;
    command.vy_mmps = -200;
    command.wz_mradps = 300;
    command.yaw_cdeg = -50;
    command.pitch_cdeg = 1234;
    command.chassis_mode = 1;
    command.fire_mode = 2;
    command.flags = vision::kFlagGimbalEnable;
    link.SetCommand(command);
    link.Start();

    /* 下位机还没出现：链路应持续重试而不是崩溃，且不会发出任何帧 */
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK(!link.GetStats().connected);
    CHECK(link.GetStats().tx_frames == 0);

    FakeMcu mcu(path);
    CHECK(mcu.Ok());
    if (!mcu.Ok())
    {
        return;
    }
    CHECK(WaitFor([&] { return link.GetStats().rx_state_frames >= 20; }, 3000));

    /* 状态回传：状态位、遥测偏移 */
    vision::StateSample sample{};
    CHECK(link.GetLatestState(sample));
    CHECK((sample.state.status_bits & vision::kStatusInitDone) != 0);
    CHECK((sample.state.status_bits & vision::kStatusHostOnline) != 0);
    CHECK(sample.state.quat[0] == 10000);
    CHECK(sample.state.gimbal_cdeg[0] == 1234);
    CHECK(sample.state.gimbal_cdeg[1] == -4321);
    CHECK(sample.state.wheel_rpm[0] == 100 && sample.state.wheel_rpm[1] == -100);
    CHECK(sample.state.wheel_rpm[2] == 200 && sample.state.wheel_rpm[3] == -200);
    CHECK(sample.state.rx_frames > 0);
    CHECK(sample.state.rx_errors == 0);

    /* 保活：期间不再调用 SetCommand，超过 200 ms 后下位机仍应判上位机在线 */
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    CHECK(link.GetLatestState(sample));
    CHECK((sample.state.status_bits & vision::kStatusHostOnline) != 0);

    /* 命令内容：第一帧带 yaw 增量，之后全部为 0，其余字段保持不变，序号连续 */
    const std::vector<RxCommand> commands = mcu.Commands();
    CHECK(commands.size() >= 40);
    if (!commands.empty())
    {
        CHECK(commands[0].yaw == -50);
        int yaw_nonzero = 0;
        long max_gap_ms = 0;
        for (size_t i = 0; i < commands.size(); ++i)
        {
            CHECK(SameExceptYaw(commands[i], command));
            if (commands[i].yaw != 0)
            {
                ++yaw_nonzero;
            }
            if (i > 0)
            {
                CHECK(commands[i].seq == static_cast<uint8_t>(commands[i - 1].seq + 1));
                const auto gap = std::chrono::duration_cast<std::chrono::milliseconds>(commands[i].time -
                                                                                         commands[i - 1].time);
                max_gap_ms = std::max<long>(max_gap_ms, static_cast<long>(gap.count()));
            }
        }
        CHECK(yaw_nonzero == 1);
        CHECK(max_gap_ms < kMaxCommandGapMs);
        std::printf("  命令帧 %zu 条，相邻最大间隔 %ld ms\n", commands.size(), max_gap_ms);
    }

    /* 更新命令：新的 yaw 增量同样只出现一次，pitch 绝对角持续保持 */
    command.yaw_cdeg = 30;
    command.pitch_cdeg = -100;
    mcu.ClearCommands();
    link.SetCommand(command);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const std::vector<RxCommand> updated = mcu.Commands();
    CHECK(updated.size() >= 10);
    int yaw_count = 0;
    for (const RxCommand &rx : updated)
    {
        CHECK(rx.pitch == -100);
        if (rx.yaw != 0)
        {
            ++yaw_count;
            CHECK(rx.yaw == 30);
        }
    }
    CHECK(yaw_count == 1);

    /* 干净链路上不应有任何解析错误 */
    const vision::LinkStats stats = link.GetStats();
    CHECK(stats.connected);
    CHECK(stats.reconnects == 0);
    CHECK(stats.parser.crc8_errors == 0);
    CHECK(stats.parser.crc16_errors == 0);
    CHECK(stats.parser.len_errors == 0);
    CHECK(stats.rx_unknown_frames == 0);
    CHECK(stats.rx_bad_payload == 0);

    /* 对照：上位机停止下发后，假下位机的 200 ms 规则必须能判离线，否则上面的保活检查没有意义 */
    link.Stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(kHostTimeoutMs + 100));
    CHECK(!mcu.HostOnline());
}

/* 拔线后检测到断开，换一块新板子后自动恢复 */
void TestReconnect()
{
    std::printf("[测试] 断线检测与自动重连\n");
    LinkPath path;
    vision::HostLink link(MakeConfig(path));
    auto mcu = std::make_unique<FakeMcu>(path);
    CHECK(mcu->Ok());
    if (!mcu->Ok())
    {
        return;
    }
    link.Start();
    CHECK(WaitFor([&] { return link.GetStats().rx_state_frames >= 10; }, 3000));
    const uint64_t before = link.GetStats().rx_state_frames;

    /* 关闭主端等价于拔掉 USB 线 */
    mcu.reset();
    CHECK(WaitFor(
        [&]
        {
            const vision::LinkStats s = link.GetStats();
            return s.reconnects >= 1 && !s.connected;
        },
        2000));

    /* 插上新的下位机：链路应自行重新打开串口，状态帧继续增长 */
    mcu = std::make_unique<FakeMcu>(path);
    CHECK(mcu->Ok());
    if (!mcu->Ok())
    {
        return;
    }
    CHECK(WaitFor(
        [&]
        {
            const vision::LinkStats s = link.GetStats();
            return s.connected && s.rx_state_frames >= before + 10;
        },
        3000));
    CHECK(WaitFor([&] { return mcu->Commands().size() >= 10; }, 1000));
    std::printf("  链路中断 %llu 次\n", static_cast<unsigned long long>(link.GetStats().reconnects));
}

/* 噪声、CRC 错误帧、载荷长度错误帧、未知命令号：统计正确，且不影响后续正常帧 */
void TestNoiseTolerance()
{
    std::printf("[测试] 噪声与坏帧容错\n");
    LinkPath path;
    vision::HostLink link(MakeConfig(path));
    FakeMcu mcu(path);
    CHECK(mcu.Ok());
    if (!mcu.Ok())
    {
        return;
    }
    link.Start();
    CHECK(WaitFor([&] { return link.GetStats().rx_state_frames >= 10; }, 3000));
    const vision::LinkStats base = link.GetStats();

    std::vector<uint8_t> noise;
    uint8_t frame[vision::kFrameMaxSize];

    /* 1. 垃圾字节，刻意不含 0xA5 */
    const uint8_t garbage[] = {0x00, 0x11, 0x22, 0x33, 0x44, 0x55};
    noise.insert(noise.end(), garbage, garbage + sizeof(garbage));

    /* 2. 状态帧载荷被翻转一个字节，CRC16 必然失败 */
    const uint8_t zeros[vision::kMcuStateSize] = {0};
    size_t size = vision::EncodeFrame(vision::kCmdMcuState, 1, zeros, sizeof(zeros), frame);
    frame[10] ^= 0xFF;
    noise.insert(noise.end(), frame, frame + size);

    /* 3. 校验正确但载荷长度不是 42 的状态帧 */
    size = vision::EncodeFrame(vision::kCmdMcuState, 2, zeros, 10, frame);
    noise.insert(noise.end(), frame, frame + size);

    /* 4. 校验正确但命令号未知的帧 */
    const uint8_t unknown_payload[] = {1, 2, 3, 4};
    size = vision::EncodeFrame(kCmdUnknown, 3, unknown_payload, sizeof(unknown_payload), frame);
    noise.insert(noise.end(), frame, frame + size);

    mcu.Inject(noise);
    CHECK(WaitFor(
        [&]
        {
            const vision::LinkStats s = link.GetStats();
            return s.rx_bad_payload > base.rx_bad_payload && s.rx_unknown_frames > base.rx_unknown_frames;
        },
        2000));

    /* 噪声之后状态帧必须继续正常到达，链路不能被拖垮 */
    const uint64_t after_noise = link.GetStats().rx_state_frames;
    CHECK(WaitFor([&] { return link.GetStats().rx_state_frames >= after_noise + 10; }, 2000));

    const vision::LinkStats stats = link.GetStats();
    CHECK(stats.rx_bad_payload - base.rx_bad_payload == 1);
    CHECK(stats.rx_unknown_frames - base.rx_unknown_frames == 1);
    CHECK(stats.parser.crc16_errors - base.parser.crc16_errors >= 1);
    CHECK(stats.parser.dropped_bytes - base.parser.dropped_bytes >= sizeof(garbage));
    CHECK(stats.connected);
    CHECK(stats.reconnects == base.reconnects);
    std::printf("  CRC16 错误 %llu 次，丢弃字节 %llu\n",
                static_cast<unsigned long long>(stats.parser.crc16_errors - base.parser.crc16_errors),
                static_cast<unsigned long long>(stats.parser.dropped_bytes - base.parser.dropped_bytes));
}
}  // namespace

/* Exported functions ------------------------------------------------------------ */
int main()
{
    TestRoundTrip();
    TestReconnect();
    TestNoiseTolerance();

    if (g_failures == 0)
    {
        std::printf("回环测试全部通过\n");
        return 0;
    }
    std::fprintf(stderr, "回环测试失败 %d 项\n", g_failures);
    return 1;
}
