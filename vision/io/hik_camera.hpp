/*
 * 海康相机取图：一个后台线程负责打开设备、取帧、转成 BGR8、断线重连
 * 数据流：相机 -> MV_CC_GetImageBuffer -> MV_CC_ConvertPixelType -> 最新帧缓存
 * 识别线程只通过 GetLatestFrame 取图，不直接碰 SDK；海康头文件只在 .cpp 中引用
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <atomic>
#include <chrono>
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
    int max_timeouts = 3;         /* 连续超时达到该次数后判定掉线并重开 */
    int reconnect_ms = 500;       /* 重新打开设备前的等待时间，单位：ms */
    unsigned int image_node_num = 4;  /* SDK 取图缓冲节点数；SDK 默认 1，转换期间会被占住导致丢帧，小于等于 0 表示沿用 SDK 默认 */
    std::vector<int> cpu_affinity = {4, 5, 6, 7};  /* 取图线程及其创建的 SDK 内部线程允许运行的 CPU 核；默认是 RK3588S 的大核，换板子要改；空表示不绑核 */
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

struct CameraStats
{
    bool connected;              /* 相机当前是否已打开并在采集 */
    uint64_t frames;             /* 成功发布的帧数 */
    uint64_t timeouts;           /* 取帧超时次数 */
    uint64_t convert_failures;   /* 像素转换失败而丢弃的帧数 */
    uint64_t open_failures;      /* 打开设备失败次数 */
    uint64_t reconnects;         /* 掉线后重开次数 */
    uint64_t param_failures;     /* 参数设置失败次数 */
    uint64_t convert_count;      /* 参与耗时统计的转换次数 */
    double convert_ms_total;     /* 转换累计耗时，单位：ms，除以 convert_count 得平均值 */
    double convert_ms_max;       /* 单次转换最大耗时，单位：ms */
};

class HikCamera
{
public:
    explicit HikCamera(const HikCameraConfig &config);
    ~HikCamera();
    HikCamera(const HikCamera &) = delete;
    HikCamera &operator=(const HikCamera &) = delete;

    /**
     * @brief 启动取图线程，只能调用一次
     *
     * @return 无返回值
     */
    void Start();

    /**
     * @brief 停止取图线程并关闭相机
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

private:
    void Run();
    void BindCpu();
    bool Open();
    void Close();
    void SetFloat(const char *name, double value);
    void SetEnum(const char *name, unsigned int value);
    void SleepInterruptible(int ms) const;

    HikCameraConfig config_;            /* 相机配置 */
    void *handle_ = nullptr;            /* SDK 句柄，仅取图线程使用 */
    std::thread thread_;                /* 取图线程 */
    std::atomic<bool> running_{false};  /* 线程运行标志 */
    std::vector<uint8_t> work_;         /* 转换用工作缓冲，仅取图线程使用 */
    uint64_t next_seq_ = 1;             /* 下一帧序号，仅取图线程使用 */

    mutable std::mutex mutex_;          /* 保护下列跨线程数据 */
    CameraFrame latest_{};              /* 最新帧 */
    CameraStats stats_{};               /* 采集统计 */
};
}  // namespace vision
