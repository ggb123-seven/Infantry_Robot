/* Includes ---------------------------------------------------------------------- */
#include "io/hik_camera.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>

#ifdef __linux__
#include <sched.h>
#endif

#include "MvCameraControl.h"
#include "io/usb_reset.hpp"

namespace vision
{
HikCamera::HikCamera(const HikCameraConfig &config) : config_(config)
{
    stats_.connected = false;
    stats_.state = CaptureState::Stopped;
}

HikCamera::~HikCamera()
{
    Stop();
}

void HikCamera::Start()
{
    if (running_.exchange(true))
    {
        return;
    }
    fatal_ = false;
    /* 先刷新心跳，避免守护线程在取像线程第一次心跳前误判卡死 */
    BeatLoop();
    thread_ = std::thread(&HikCamera::Run, this);
    watchdog_ = std::thread(&HikCamera::Watchdog, this);
}

void HikCamera::Stop()
{
    running_ = false;
    {
        /* 先拿一次锁再通知，避免等待方刚检查完条件、尚未进入等待时丢失唤醒 */
        std::lock_guard<std::mutex> lock(reset_mutex_);
    }
    reset_cv_.notify_all();
    /* 先停守护线程，保证停止过程中不会再触发复位 */
    if (watchdog_.joinable())
    {
        watchdog_.join();
    }
    if (thread_.joinable())
    {
        thread_.join();
    }
    SetState(CaptureState::Stopped);
}

bool HikCamera::GetLatestFrame(CameraFrame &frame, uint64_t last_seq) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.seq == 0 || latest_.seq <= last_seq)
    {
        return false;
    }
    frame = latest_;
    return true;
}

CameraStats HikCamera::GetStats() const
{
    CameraStats s;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        s = stats_;
    }
    s.fatal = fatal_.load();
    s.state = static_cast<CaptureState>(state_.load());
    const int64_t now = NowNs();
    const int64_t loop_beat = loop_beat_ns_.load();
    const int64_t frame_beat = frame_beat_ns_.load();
    s.since_loop_beat_ms = (s.state != CaptureState::Stopped && loop_beat != 0)
                               ? static_cast<double>(now - loop_beat) / 1e6
                               : 0.0;
    s.since_frame_ms = (frame_beat != 0) ? static_cast<double>(now - frame_beat) / 1e6 : 0.0;
    return s;
}

void HikCamera::RequestReset()
{
    reset_requested_ = true;
}

int64_t HikCamera::NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void HikCamera::SetState(CaptureState state)
{
    state_.store(static_cast<int>(state));
}

void HikCamera::BeatLoop()
{
    loop_beat_ns_.store(NowNs());
}

void HikCamera::SleepInterruptible(int ms)
{
    /* 分片睡眠，保证 Stop 能在 10ms 内生效 */
    for (int waited = 0; waited < ms && running_; waited += 10)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

void HikCamera::SetFloat(const char *name, double value)
{
    const int ret = MV_CC_SetFloatValue(handle_, name, static_cast<float>(value));
    BeatLoop();
    if (ret != MV_OK)
    {
        std::fprintf(stderr, "[camera] SetFloat(%s, %g) 失败: %#x\n", name, value,
                     static_cast<unsigned int>(ret));
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.param_failures++;
    }
}

void HikCamera::SetEnum(const char *name, unsigned int value)
{
    const int ret = MV_CC_SetEnumValue(handle_, name, value);
    BeatLoop();
    if (ret != MV_OK)
    {
        std::fprintf(stderr, "[camera] SetEnum(%s, %u) 失败: %#x\n", name, value,
                     static_cast<unsigned int>(ret));
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.param_failures++;
    }
}

bool HikCamera::Open()
{
    MV_CC_DEVICE_INFO_LIST list;
    std::memset(&list, 0, sizeof(list));
    const int enum_ret = MV_CC_EnumDevices(MV_USB_DEVICE, &list);
    BeatLoop();
    if (enum_ret != MV_OK || list.nDeviceNum == 0)
    {
        return false;
    }

    /* 只取第一个设备；多相机场景再按序列号选 */
    if (MV_CC_CreateHandle(&handle_, list.pDeviceInfo[0]) != MV_OK)
    {
        handle_ = nullptr;
        return false;
    }
    const int open_ret = MV_CC_OpenDevice(handle_);
    BeatLoop();
    if (open_ret != MV_OK)
    {
        MV_CC_DestroyHandle(handle_);
        handle_ = nullptr;
        return false;
    }

    /* 不改 ROI：分辨率沿用相机用户参数集里保存的值 */
    SetEnum("TriggerMode", 0);        /* 关闭外部触发，自由运行 */
    SetEnum("BalanceWhiteAuto", 2);   /* 自动白平衡：连续 */
    SetEnum("ExposureAuto", 0);       /* 手动曝光 */
    SetEnum("GainAuto", 0);           /* 手动增益 */
    SetFloat("ExposureTime", config_.exposure_us);
    SetFloat("Gain", config_.gain);
    if (config_.frame_rate > 0.0)
    {
        const int ret = MV_CC_SetFrameRate(handle_, static_cast<float>(config_.frame_rate));
        BeatLoop();
        if (ret != MV_OK)
        {
            std::fprintf(stderr, "[camera] SetFrameRate 失败: %#x\n", static_cast<unsigned int>(ret));
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.param_failures++;
        }
    }
    else
    {
        /* 相机会保留上次设置的限帧，填 0 时必须显式关闭，否则实际帧率不是满速 */
        const int ret = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", false);
        BeatLoop();
        if (ret != MV_OK)
        {
            std::fprintf(stderr, "[camera] 关闭限帧失败: %#x\n", static_cast<unsigned int>(ret));
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.param_failures++;
        }
    }

    /* 必须在 StartGrabbing 之前设置：SDK 默认只有 1 个节点，转换期间新帧无处存放会被直接丢弃 */
    if (config_.image_node_num > 0)
    {
        const int ret = MV_CC_SetImageNodeNum(handle_, config_.image_node_num);
        BeatLoop();
        if (ret != MV_OK)
        {
            std::fprintf(stderr, "[camera] SetImageNodeNum(%u) 失败: %#x\n", config_.image_node_num,
                         static_cast<unsigned int>(ret));
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.param_failures++;
        }
    }

    const int start_ret = MV_CC_StartGrabbing(handle_);
    BeatLoop();
    if (start_ret != MV_OK)
    {
        Close();
        return false;
    }
    return true;
}

void HikCamera::Close()
{
    if (handle_ == nullptr)
    {
        return;
    }
    MV_CC_StopGrabbing(handle_);
    MV_CC_CloseDevice(handle_);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    BeatLoop();
}

void HikCamera::BindThread(const std::vector<int> &cpus, const char *who)
{
#ifdef __linux__
    if (cpus.empty())
    {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (const int cpu : cpus)
    {
        if (cpu >= 0 && cpu < CPU_SETSIZE)
        {
            CPU_SET(cpu, &set);
        }
    }
    /* pid 填 0 表示只绑当前线程；之后由本线程创建的线程（包括 SDK 内部线程）会继承该掩码 */
    if (sched_setaffinity(0, sizeof(set), &set) != 0)
    {
        std::fprintf(stderr, "[camera] %s线程绑核失败，继续不绑核运行: %s\n", who, std::strerror(errno));
    }
#else
    (void)cpus;
    (void)who;
#endif
}

void HikCamera::HandoffReset()
{
    /* 调用前句柄必须已关闭；此状态下不更新心跳，守护线程也不做卡死判定 */
    SetState(CaptureState::WaitReset);
    {
        std::unique_lock<std::mutex> lock(reset_mutex_);
        const uint64_t generation = reset_generation_;
        reset_pending_ = true;
        reset_cv_.notify_all();
        /* 带超时的等待只是兜底，正常由守护线程复位结束或 Stop 唤醒 */
        while (running_ && reset_generation_ == generation)
        {
            reset_cv_.wait_for(lock, std::chrono::milliseconds(100));
        }
    }
    /* 复位后给 SDK 与设备留出就绪时间，仍处于等待复位状态 */
    SleepInterruptible(config_.reconnect_ms);
    BeatLoop();
}

bool HikCamera::DoUsbReset(const char *reason)
{
    if (!config_.usb_reset_enable)
    {
        return false;
    }
    /* 冷却未到时等冷却结束再复位，不丢弃本次请求 */
    const int64_t cooldown_ns = static_cast<int64_t>(config_.reset_cooldown_ms) * 1000000;
    const int64_t since_last = NowNs() - last_reset_ns_;
    if (last_reset_ns_ != 0 && since_last < cooldown_ns)
    {
        SleepInterruptible(static_cast<int>((cooldown_ns - since_last) / 1000000));
    }
    if (!running_)
    {
        return false;
    }

    std::fprintf(stderr, "[camera] %s：USB 复位 %04x:%04x\n", reason, config_.usb_vid, config_.usb_pid);
    std::string err;
    bool ok = UsbReset(config_.usb_vid, config_.usb_pid, &err);
    last_reset_ns_ = NowNs();
    if (ok)
    {
        /* 等设备重新出现在 sysfs；实测端口复位后设备号不变、立即可见，这里仍按重新枚举处理 */
        ok = false;
        for (int waited = 0; waited <= config_.reset_wait_ms && running_; waited += 50)
        {
            if (UsbFind(config_.usb_vid, config_.usb_pid, nullptr))
            {
                ok = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (!ok)
        {
            err = "复位后设备未在限时内重新出现";
        }
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (ok)
        {
            stats_.usb_resets++;
        }
        else
        {
            stats_.usb_reset_failures++;
        }
    }
    if (!ok)
    {
        std::fprintf(stderr, "[camera] USB 复位失败: %s\n", err.c_str());
    }
    return ok;
}

void HikCamera::Watchdog()
{
    BindThread(config_.watchdog_cpu_affinity, "守护");
    bool in_hang = false;       /* 是否处于一次卡死过程中 */
    int64_t hang_beat = 0;      /* 本次卡死时停住的心跳值，心跳变化即视为恢复 */
    int64_t hang_reset_ns = 0;  /* 本次卡死强制复位结束的时刻 */
    const int64_t hang_ns = static_cast<int64_t>(config_.hang_ms) * 1000000;

    while (running_)
    {
        bool pending = false;
        {
            std::unique_lock<std::mutex> lock(reset_mutex_);
            reset_cv_.wait_for(lock, std::chrono::milliseconds(100),
                               [this] { return !running_ || reset_pending_; });
            pending = reset_pending_;
        }
        if (!running_)
        {
            break;
        }

        /* 第 2 级：取像线程已关闭句柄并在等待，复位成败都要通知它，由它重开后再判断 */
        if (pending)
        {
            DoUsbReset("交接复位");
            {
                std::lock_guard<std::mutex> lock(reset_mutex_);
                reset_pending_ = false;
                reset_generation_++;
            }
            reset_cv_.notify_all();
            in_hang = false;
            continue;
        }

        /* 第 3 级：卡死判定；fatal 置位后不再动作，等上层退出进程 */
        if (fatal_)
        {
            continue;
        }
        const auto state = static_cast<CaptureState>(state_.load());
        if (state == CaptureState::WaitReset || state == CaptureState::Stopped)
        {
            in_hang = false;
            continue;
        }
        const int64_t beat = loop_beat_ns_.load();
        const int64_t idle_ns = NowNs() - beat;
        if (idle_ns < hang_ns)
        {
            in_hang = false;
            continue;
        }
        if (!in_hang || beat != hang_beat)
        {
            in_hang = true;
            hang_beat = beat;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stats_.hangs++;
            }
            std::fprintf(stderr, "[camera] 取像线程 %.0fms 无心跳（状态=%d），强制复位\n",
                         static_cast<double>(idle_ns) / 1e6, static_cast<int>(state));
            DoUsbReset("取像线程卡死");
            hang_reset_ns = NowNs();
            continue;
        }
        if (NowNs() - hang_reset_ns >= hang_ns)
        {
            fatal_ = true;
            std::fprintf(stderr, "[camera] 强制复位后取像线程仍无心跳，置位 fatal，需要上层退出进程\n");
        }
    }
}

void HikCamera::Run()
{
    /* 必须在第一次 Open 之前绑核，保证 SDK 内部收帧线程创建时就继承到掩码 */
    BindThread(config_.cpu_affinity, "取像");
    int open_failures_in_row = 0;  /* 连续打开失败次数，达到阈值走第 2 级 */
    int empty_reopens = 0;         /* 连续软重开且期间一帧未出的次数，达到阈值走第 2 级 */

    while (running_)
    {
        SetState(CaptureState::Opening);
        BeatLoop();
        const auto open_begin = std::chrono::steady_clock::now();
        if (!Open())
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stats_.open_failures++;
            }
            if (config_.usb_reset_enable && ++open_failures_in_row >= config_.reset_after_open_failures)
            {
                open_failures_in_row = 0;
                HandoffReset();
                continue;
            }
            SetState(CaptureState::Reopening);
            SleepInterruptible(config_.reconnect_ms);
            continue;
        }
        open_failures_in_row = 0;
        /* 打印打开耗时，用于核对 hang_ms 是否明显大于单次打开耗时 */
        std::fprintf(stderr, "[camera] 打开耗时 %.0fms\n",
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - open_begin).count());
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.connected = true;
        }
        SetState(CaptureState::Grabbing);

        int timeouts = 0;
        bool got_frame = false;   /* 本次打开期间是否发布过帧 */
        bool want_reset = false;  /* 收到 RequestReset */
        while (running_)
        {
            if (reset_requested_.exchange(false))
            {
                want_reset = true;
                break;
            }
            MV_FRAME_OUT raw;
            std::memset(&raw, 0, sizeof(raw));
            const int ret = MV_CC_GetImageBuffer(handle_, &raw, static_cast<unsigned int>(config_.timeout_ms));
            BeatLoop();
            if (ret != MV_OK)
            {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    stats_.timeouts++;
                }
                if (++timeouts >= config_.max_timeouts)
                {
                    break;
                }
                continue;
            }
            timeouts = 0;
            const auto rx_time = std::chrono::steady_clock::now();

            const int width = raw.stFrameInfo.nWidth;
            const int height = raw.stFrameInfo.nHeight;
            work_.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);

            /* 用 SDK 自带转换，Bayer 与灰度等格式都由它处理，不支持时返回错误而不是抛异常 */
            MV_CC_PIXEL_CONVERT_PARAM cvt;
            std::memset(&cvt, 0, sizeof(cvt));
            cvt.nWidth = raw.stFrameInfo.nWidth;
            cvt.nHeight = raw.stFrameInfo.nHeight;
            cvt.pSrcData = raw.pBufAddr;
            cvt.nSrcDataLen = raw.stFrameInfo.nFrameLen;
            cvt.enSrcPixelType = raw.stFrameInfo.enPixelType;
            cvt.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
            cvt.pDstBuffer = work_.data();
            cvt.nDstBufferSize = static_cast<unsigned int>(work_.size());
            const auto cvt_begin = std::chrono::steady_clock::now();
            const int cvt_ret = MV_CC_ConvertPixelType(handle_, &cvt);
            const double cvt_ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cvt_begin).count();

            const uint32_t frame_num = raw.stFrameInfo.nFrameNum;
            const uint64_t device_ts = (static_cast<uint64_t>(raw.stFrameInfo.nDevTimeStampHigh) << 32) |
                                       static_cast<uint64_t>(raw.stFrameInfo.nDevTimeStampLow);
            MV_CC_FreeImageBuffer(handle_, &raw);
            BeatLoop();

            /* 锁只包住统计与发布，SDK 调用都在锁外，保证守护线程更新统计时不会被卡住 */
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stats_.convert_count++;
                stats_.convert_ms_total += cvt_ms;
                if (cvt_ms > stats_.convert_ms_max)
                {
                    stats_.convert_ms_max = cvt_ms;
                }
                if (cvt_ret != MV_OK)
                {
                    stats_.convert_failures++;
                    continue;
                }
                latest_.bgr.swap(work_);
                latest_.width = width;
                latest_.height = height;
                latest_.seq = next_seq_++;
                latest_.frame_num = frame_num;
                latest_.device_ts = device_ts;
                latest_.rx_time = rx_time;
                stats_.frames++;
            }
            frame_beat_ns_.store(NowNs());
            got_frame = true;
        }

        Close();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.connected = false;
        }
        if (!running_)
        {
            break;
        }

        /* 主动请求：允许复位时走第 2 级，否则只做一次软重开 */
        if (want_reset && config_.usb_reset_enable)
        {
            empty_reopens = 0;
            HandoffReset();
            continue;
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.reconnects++;
        }
        empty_reopens = got_frame ? 0 : empty_reopens + 1;
        if (config_.usb_reset_enable && empty_reopens >= config_.reset_after_empty_reopens)
        {
            empty_reopens = 0;
            HandoffReset();
            continue;
        }
        SetState(CaptureState::Reopening);
        SleepInterruptible(config_.reconnect_ms);
    }
    SetState(CaptureState::Stopped);
}
}  // namespace vision
