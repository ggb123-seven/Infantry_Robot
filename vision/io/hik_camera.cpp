/* Includes ---------------------------------------------------------------------- */
#include "io/hik_camera.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>

#ifdef __linux__
#include <sched.h>
#endif

#include "MvCameraControl.h"

namespace vision
{
HikCamera::HikCamera(const HikCameraConfig &config) : config_(config)
{
    stats_.connected = false;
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
    thread_ = std::thread(&HikCamera::Run, this);
}

void HikCamera::Stop()
{
    running_ = false;
    if (thread_.joinable())
    {
        thread_.join();
    }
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
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

void HikCamera::SleepInterruptible(int ms) const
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
    if (MV_CC_EnumDevices(MV_USB_DEVICE, &list) != MV_OK || list.nDeviceNum == 0)
    {
        return false;
    }

    /* 只取第一个设备；多相机场景再按序列号选 */
    if (MV_CC_CreateHandle(&handle_, list.pDeviceInfo[0]) != MV_OK)
    {
        handle_ = nullptr;
        return false;
    }
    if (MV_CC_OpenDevice(handle_) != MV_OK)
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
        if (ret != MV_OK)
        {
            std::fprintf(stderr, "[camera] SetImageNodeNum(%u) 失败: %#x\n", config_.image_node_num,
                         static_cast<unsigned int>(ret));
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.param_failures++;
        }
    }

    if (MV_CC_StartGrabbing(handle_) != MV_OK)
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
}

void HikCamera::BindCpu()
{
#ifdef __linux__
    if (config_.cpu_affinity.empty())
    {
        return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    for (const int cpu : config_.cpu_affinity)
    {
        if (cpu >= 0 && cpu < CPU_SETSIZE)
        {
            CPU_SET(cpu, &set);
        }
    }
    /* pid 填 0 表示只绑当前线程；之后由本线程打开设备时创建的 SDK 内部线程会继承该掩码，重连重开时同理 */
    if (sched_setaffinity(0, sizeof(set), &set) != 0)
    {
        std::fprintf(stderr, "[camera] 绑核失败，继续不绑核运行: %s\n", std::strerror(errno));
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.param_failures++;
    }
#endif
}

void HikCamera::Run()
{
    /* 必须在第一次 Open 之前绑核，保证 SDK 内部收帧线程创建时就继承到掩码 */
    BindCpu();
    while (running_)
    {
        if (!Open())
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stats_.open_failures++;
            }
            SleepInterruptible(config_.reconnect_ms);
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.connected = true;
        }

        int timeouts = 0;
        while (running_)
        {
            MV_FRAME_OUT raw;
            std::memset(&raw, 0, sizeof(raw));
            const int ret = MV_CC_GetImageBuffer(handle_, &raw, static_cast<unsigned int>(config_.timeout_ms));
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

        Close();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stats_.connected = false;
            if (running_)
            {
                stats_.reconnects++;
            }
        }
        SleepInterruptible(config_.reconnect_ms);
    }
}
}  // namespace vision
