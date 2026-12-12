/*
 * 海康相机取图：取像线程负责打开设备、取帧、转成 BGR8、断线重开；守护线程只看心跳，必要时做 USB 端口复位
 * 数据流：相机 -> MV_CC_GetImageBuffer -> MV_CC_ConvertPixelType -> 最新帧缓存
 * 识别线程只通过 GetLatestFrame 取图，不直接碰 SDK；海康头文件只在 .cpp 中引用
 *
 * 恢复分三级：
 *   1 软重开：连续超时达到 max_timeouts，取像线程自己关闭再打开
 *   2 交接复位：连续打开失败达到阈值，或连续多次软重开后仍一帧没出；取像线程先关闭句柄，
 *     进入等待复位状态，由守护线程复位并等设备重新枚举后通知它重开
 *   3 强制复位：取像线程心跳超过 hang_ms 没更新，说明卡在 SDK 调用里无法交接，守护线程直接复位；
 *     复位后仍卡住则置位 fatal，交给上层退出进程
 * 只有取像线程碰 SDK 句柄，且从不在持有 mutex_ 时调用 SDK；守护线程判定卡死只读原子心跳，
 * 只在更新统计时短暂拿 mutex_，因此不会被卡在 SDK 里的取像线程连带卡住
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace vision
{
struct HikCameraConfig
{
    double exposure_us = 6000.0;  /* 曝光时间，单位：us，手动曝光；限帧 150 时上限约 6600，再大会拉低帧率 */
    double gain = 12.0;           /* 增益，单位：dB，手动增益；实测该相机 16 可设、17 超出范围，设置失败时相机会保留上次的值 */
    double frame_rate = 150.0;    /* 限帧，单位：FPS，小于等于 0 表示不设置 */
    int timeout_ms = 100;         /* 单次取帧超时，单位：ms */
    int max_timeouts = 3;         /* 连续超时达到该次数后判定掉线并软重开（第 1 级） */
    int reconnect_ms = 500;       /* 重新打开设备前的等待时间，单位：ms */
    unsigned int image_node_num = 4;  /* SDK 取图缓冲节点数；SDK 默认 1，转换期间会被占住导致丢帧，小于等于 0 表示沿用 SDK 默认 */
    std::vector<int> cpu_affinity = {4, 5, 6, 7};  /* 取图线程及其创建的 SDK 内部线程允许运行的 CPU 核；默认是 RK3588S 的大核，换板子要改；空表示不绑核 */

    bool usb_reset_enable = true;      /* 是否允许第 2、3 级 USB 复位；关闭后只做软重开 */
    uint16_t usb_vid = 0x2bdf;         /* 相机 USB 厂商号，海康为 0x2bdf */
    uint16_t usb_pid = 0x0001;         /* 相机 USB 产品号 */
    int reset_after_open_failures = 3; /* 连续打开失败达到该次数触发第 2 级复位 */
    int reset_after_empty_reopens = 2; /* 连续软重开且期间一帧未出达到该次数触发第 2 级复位 */
    int hang_ms = 3000;                /* 取像线程心跳超过该时间未更新判定卡死，触发第 3 级，单位：ms；须明显大于 timeout_ms 与单次打开耗时 */
    int reset_cooldown_ms = 5000;      /* 两次复位最小间隔，单位：ms；实测 SDK 打开设备时自身也会触发一次端口复位，间隔不能太短 */
    int reset_wait_ms = 3000;          /* 复位后等待设备重新枚举的最长时间，单位：ms */
    std::vector<int> watchdog_cpu_affinity = {0, 1, 2, 3};  /* 守护线程允许运行的 CPU 核，默认 RK3588S 小核；空表示不绑核 */
};

struct CameraFrame
{
    std::vector<uint8_t> bgr;                       /* BGR8 紧凑排列，长度 width*height*3 */
    int width = 0;                                  /* 图像宽度 */
    int height = 0;                                 /* 图像高度 */
    uint64_t seq = 0;                               /* 上位机侧递增序号，从 1 开始 */
    uint32_t frame_num = 0;                         /* 相机侧帧号，用于核对丢帧 */
    uint64_t device_ts = 0;                         /* 相机设备时间戳，单位由相机决定 */
    std::chrono::steady_clock::time_point rx_time;  /* 上位机取到该帧的时刻 */
};

/* 取像线程状态，守护线程据此决定是否做卡死判定 */
enum class CaptureState : int
{
    Stopped = 0,    /* 线程未运行 */
    Opening = 1,    /* 正在枚举、打开、设参数 */
    Grabbing = 2,   /* 正在取帧 */
    Reopening = 3,  /* 软重开前的等待 */
    WaitReset = 4,  /* 句柄已关闭，等守护线程复位完成；此状态不更新心跳，也不做卡死判定 */
};

struct CameraStats
{
    bool connected;              /* 相机当前是否已打开并在采集 */
    uint64_t frames;             /* 成功发布的帧数 */
    uint64_t timeouts;           /* 取帧超时次数 */
    uint64_t convert_failures;   /* 像素转换失败而丢弃的帧数 */
    uint64_t open_failures;      /* 打开设备失败次数 */
    uint64_t reconnects;         /* 掉线后软重开次数（第 1 级） */
    uint64_t param_failures;     /* 参数设置失败次数 */
    uint64_t convert_count;      /* 参与耗时统计的转换次数 */
    double convert_ms_total;     /* 转换累计耗时，单位：ms，除以 convert_count 得平均值 */
    double convert_ms_max;       /* 单次转换最大耗时，单位：ms */

    uint64_t usb_resets;         /* 成功执行的 USB 复位次数（第 2、3 级合计） */
    uint64_t usb_reset_failures; /* USB 复位失败或复位后设备未在限时内重新出现的次数 */
    uint64_t hangs;              /* 判定取像线程卡死的次数（第 3 级触发次数） */
    bool fatal;                  /* 强制复位后取像线程仍卡死；置位后不能再调 Stop，上层应直接退出进程 */
    CaptureState state;          /* 取像线程当前状态 */
    double since_loop_beat_ms;   /* 距取像线程上次心跳的时间，单位：ms，未启动时为 0 */
    double since_frame_ms;       /* 距上次发布帧的时间，单位：ms，尚未出图时为 0 */
};

class HikCamera
{
public:
    explicit HikCamera(const HikCameraConfig &config);
    ~HikCamera();
    HikCamera(const HikCamera &) = delete;
    HikCamera &operator=(const HikCamera &) = delete;

    /**
     * @brief 启动取像线程与守护线程，只能调用一次
     *
     * @return 无返回值
     */
    void Start();

    /**
     * @brief 停止两个线程并关闭相机；先停守护线程，保证停止过程中不会触发复位
     *        fatal 置位后取像线程卡在 SDK 里，调用本函数会一直阻塞，上层应直接退出进程
     *
     * @return 无返回值
     */
    void Stop();

    /**
     * @brief 取最新帧，仅当比 last_seq 更新时才拷贝
     *
     * @param frame 输出帧
     * @param last_seq 调用方已处理过的序号，首次传 0
     * @return bool 取到了更新的帧返回 true
     */
    bool GetLatestFrame(CameraFrame &frame, uint64_t last_seq) const;

    /**
     * @brief 取采集统计快照
     *
     * @return CameraStats 统计快照
     */
    CameraStats GetStats() const;

    /**
     * @brief 请求主动走一次第 2 级交接复位，用于验证交接流程；取像线程在下一次取帧返回后响应
     *        usb_reset_enable 为 false 时只会触发一次软重开
     *
     * @return 无返回值
     */
    void RequestReset();

private:
    void Run();
    void Watchdog();
    static void BindThread(const std::vector<int> &cpus, const char *who);
    bool Open();
    void Close();
    void SetFloat(const char *name, double value);
    void SetEnum(const char *name, unsigned int value);
    void SleepInterruptible(int ms);

    /* 取像线程侧：关闭句柄后调用，提交复位请求并阻塞到守护线程完成或停止 */
    void HandoffReset();
    /* 守护线程侧：执行一次复位并等设备重新枚举，返回是否成功；会遵守冷却时间 */
    bool DoUsbReset(const char *reason);

    static int64_t NowNs();
    void SetState(CaptureState state);
    void BeatLoop();

    HikCameraConfig config_;            /* 相机配置 */
    void *handle_ = nullptr;            /* SDK 句柄，仅取像线程使用 */
    std::thread thread_;                /* 取像线程 */
    std::thread watchdog_;              /* 守护线程 */
    std::atomic<bool> running_{false};  /* 线程运行标志 */
    std::vector<uint8_t> work_;         /* 转换用工作缓冲，仅取像线程使用 */
    uint64_t next_seq_ = 1;             /* 下一帧序号，仅取像线程使用 */

    /* 心跳与状态：取像线程写、守护线程与 GetStats 读，均为原子量，读写都不拿锁 */
    std::atomic<int64_t> loop_beat_ns_{0};   /* 每次 SDK 调用返回时更新，单位：ns */
    std::atomic<int64_t> frame_beat_ns_{0};  /* 每发布一帧更新，单位：ns */
    std::atomic<int> state_{static_cast<int>(CaptureState::Stopped)};  /* CaptureState */
    std::atomic<bool> reset_requested_{false};  /* RequestReset 置位，取像线程取走 */
    std::atomic<bool> fatal_{false};            /* 见 CameraStats::fatal */

    /* 交接复位：取像线程置 reset_pending_ 后等 reset_generation_ 变化；守护线程复位后加 1 并通知 */
    std::mutex reset_mutex_;
    std::condition_variable reset_cv_;
    bool reset_pending_ = false;        /* 受 reset_mutex_ 保护 */
    uint64_t reset_generation_ = 0;     /* 受 reset_mutex_ 保护，每次复位结束（无论成败）加 1 */
    int64_t last_reset_ns_ = 0;         /* 上次复位时刻，仅守护线程使用，用于冷却 */

    mutable std::mutex mutex_;          /* 保护下列跨线程数据 */
    CameraFrame latest_{};              /* 最新帧 */
    CameraStats stats_{};               /* 采集统计；fatal、state 与两个时间字段在 GetStats 中由原子量填充 */
};
}  // namespace vision
