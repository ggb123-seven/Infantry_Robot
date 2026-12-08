/*
 * 上下位机应用层消息，字段布局与下位机 User/device/host_link.h 的 packed 结构体一致
 * 打包与解包按字节显式处理小端，不依赖结构体内存布局
 * 字段依据：docs/analysis/host_link_protocol_v1.md 第 5 节
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <cstddef>
#include <cstdint>

namespace vision
{
constexpr uint16_t kCmdHostCommand = 0x7F01;  /* 上位机下发命令的命令号 */
constexpr uint16_t kCmdMcuState = 0x7F02;     /* 下位机上报状态的命令号 */
constexpr size_t kHostCommandSize = 14;       /* 下发命令载荷长度，单位：字节 */
constexpr size_t kMcuStateSize = 42;          /* 上报状态载荷长度，单位：字节 */

constexpr uint32_t kStatusInitDone = 1u << 0;          /* 状态位：下位机初始化完成 */
constexpr uint32_t kStatusHostOnline = 1u << 1;        /* 状态位：下位机判定上位机在线 */
constexpr uint32_t kStatusTelemetryMissing = 1u << 2;  /* 状态位：姿态与底盘遥测尚未接入 */
constexpr uint8_t kFlagGimbalEnable = 1u << 0;         /* 命令标志位：云台使能 */

/* 上位机下发命令，yaw 为增量，pitch 为绝对角 */
struct HostCommand
{
    int16_t vx_mmps;       /* 底盘 x 轴速度，单位：mm/s */
    int16_t vy_mmps;       /* 底盘 y 轴速度，单位：mm/s */
    int16_t wz_mradps;     /* 底盘 z 轴角速度，单位：mrad/s */
    int16_t yaw_cdeg;      /* 云台 yaw 增量，单位：0.01 deg */
    int16_t pitch_cdeg;    /* 云台 pitch 绝对角，单位：0.01 deg */
    uint8_t chassis_mode;  /* 底盘模式，与固件 Chassis_Mode_t 一致 */
    uint8_t fire_mode;     /* 发射模式，0 停止，1 单发，2 连发 */
    uint8_t flags;         /* 标志位，bit0 云台使能 */
};

/* 下位机上报状态 */
struct McuState
{
    /* 运行信息 */
    uint32_t tick_ms;      /* 固件运行时间，单位：ms */
    uint32_t status_bits;  /* 状态位 */
    uint16_t last_rx_seq;  /* 最近一帧命令的序号 */
    uint32_t rx_frames;    /* 固件已接收有效命令帧数 */
    uint32_t rx_errors;    /* 固件解析丢弃与校验失败计数 */
    uint32_t tx_frames;    /* 固件已发送状态帧数 */

    /* 遥测 */
    int16_t quat[4];         /* 姿态四元数，放大 10000 倍 */
    int16_t gimbal_cdeg[2];  /* 云台 yaw、pitch，单位：0.01 deg */
    int16_t wheel_rpm[4];    /* 四轮转速，单位：rpm */
};

/* Exported functions ------------------------------------------------------------ */
/**
 * @brief 把下发命令打包为 14 字节载荷，保留字节固定写 0
 *
 * @param command 下发命令
 * @param out 输出缓冲区，容量不小于 kHostCommandSize
 * @return 无返回值
 */
void PackHostCommand(const HostCommand &command, uint8_t *out);

/**
 * @brief 从载荷解出下位机状态，信任边界：载荷来自串口
 *
 * @param payload 载荷首地址
 * @param len 载荷长度，单位：字节
 * @param state 输出状态
 * @return bool 载荷长度正确并解包成功返回 true
 */
bool UnpackMcuState(const uint8_t *payload, size_t len, McuState &state);
}  // namespace vision
