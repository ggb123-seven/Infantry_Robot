/*
 * 上位机通信链路设备层
 *
 * 承载 DJI 风格二进制帧，向上位机周期上报机器人状态，接收上位机下发的控制命令
 * 只负责协议、在线检测与命令快照，不直接驱动任何控制模块，命令是否生效由模块层决定
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <stdbool.h>
#include <stdint.h>

#include "component/frame_protocol.h"

/* Exported constants ------------------------------------------------------- */
/* 命令号，私有区间 0x7F00~0x7FFF，避开 DJI 2027 协议已占用的 0x0001~0x0311 与 0x0A01~0x0A06 */
#define HOST_LINK_CMD_ID_COMMAND (0x7F01U) /* 上位机下发控制命令 */
#define HOST_LINK_CMD_ID_STATE (0x7F02U)   /* 下位机上报机器人状态 */

/* 上位机失联判据，超过该时间没有有效命令帧即视为离线，单位：ms */
#define HOST_LINK_TIMEOUT_MS (200U)

/* 状态位定义，随状态帧上报，由任务层按当前运行情况组合 */
#define HOST_LINK_STATUS_INIT_DONE (1UL << 0)       /* Task_Init 完成 */
#define HOST_LINK_STATUS_HOST_ONLINE (1UL << 1)     /* 上位机命令帧在线 */
#define HOST_LINK_STATUS_TELEMETRY_STALE (1UL << 2) /* 姿态与底盘遥测尚未接入 */

/* Exported types -----------------------------------------------------------
 * 两个结构体的字段顺序即线上字节顺序，两端必须逐字节一致，单位写在字段行尾
 */
typedef struct __attribute__((packed))
{
    int16_t vx_mmps;      /* 底盘 x 轴速度，单位：mm/s */
    int16_t vy_mmps;      /* 底盘 y 轴速度，单位：mm/s */
    int16_t wz_mradps;    /* 底盘 z 轴角速度，单位：mrad/s */
    int16_t yaw_cdeg;     /* 云台 yaw 增量，单位：0.01 deg */
    int16_t pitch_cdeg;   /* 云台 pitch 绝对角，单位：0.01 deg */
    uint8_t chassis_mode; /* 底盘模式，取值与 Chassis_Mode_t 一致 */
    uint8_t fire_mode;    /* 发射模式，0 停止 1 单发 2 连发 */
    uint8_t flags;        /* bit0 云台使能，其余保留 */
    uint8_t reserved;     /* 保留，必须写 0 */
} HostLink_Command_t;

typedef struct __attribute__((packed))
{
    uint32_t tick_ms;       /* 系统运行时间，单位：ms */
    uint32_t status_bits;   /* 状态位，取自 HOST_LINK_STATUS_* */
    uint16_t last_rx_seq;   /* 最近一帧命令的序号 */
    uint32_t rx_frames;     /* 已接收有效命令帧数 */
    uint32_t rx_errors;     /* 帧解析丢弃与校验失败计数 */
    uint32_t tx_frames;     /* 已发送状态帧数 */
    int16_t quat[4];        /* 姿态四元数，乘以 10000，遥测未接入时为 0 */
    int16_t gimbal_cdeg[2]; /* 云台 yaw 与 pitch 角，单位：0.01 deg，遥测未接入时为 0 */
    int16_t wheel_rpm[4];   /* 四轮转速，单位：rpm，遥测未接入时为 0 */
} HostLink_State_t;

/* 链路统计，供控制台命令输出 */
typedef struct
{
    uint32_t rx_frames;   /* 已接收有效命令帧数 */
    uint32_t rx_errors;   /* 帧解析错误计数 */
    uint32_t tx_frames;   /* 已发送状态帧数 */
    uint32_t last_rx_ms;  /* 最近一帧有效命令的到达时刻，单位：ms */
    uint16_t last_rx_seq; /* 最近一帧命令的序号 */
    bool online;          /* 上位机是否在线 */
} HostLink_Stats_t;

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 初始化链路状态与帧解析器
 *
 * @return 无返回值
 */
void HostLink_Init(void);

/**
 * @brief 判断一包数据是否属于二进制帧
 *
 * @param first_byte 数据包首字节
 * @return bool 属于二进制帧返回 true，属于文本命令返回 false
 */
bool HostLink_IsFrameData(uint8_t first_byte);

/**
 * @brief 向链路喂入一包 USB 数据
 *
 * @param data 数据首地址
 * @param length 数据字节数
 * @param now_ms 收到该包数据的时刻，单位：ms
 * @return uint8_t 本次解析出的有效命令帧数
 */
uint8_t HostLink_Feed(const uint8_t *data, uint16_t length, uint32_t now_ms);

/**
 * @brief 按当前时间刷新在线状态与失联处理
 *
 * @param now_ms 当前系统时间，单位：ms
 * @return 无返回值
 */
void HostLink_Update(uint32_t now_ms);

/**
 * @brief 查询是否已有有效命令
 *
 * @return bool 存在有效且在线的命令返回 true
 */
bool HostLink_HasCommand(void);

/**
 * @brief 取最近一帧命令快照
 *
 * @return const HostLink_Command_t * 命令快照地址，无有效命令时为零值
 */
const HostLink_Command_t *HostLink_GetCommand(void);

/**
 * @brief 组一帧机器人状态
 *
 * @param out 输出缓冲首地址
 * @param capacity 输出缓冲容量，单位：字节
 * @param now_ms 当前系统时间，单位：ms
 * @param status_bits 状态位，取自 HOST_LINK_STATUS_*
 * @return uint16_t 成功返回整帧字节数，容量不足返回 0
 */
uint16_t HostLink_PackState(uint8_t *out, uint16_t capacity, uint32_t now_ms, uint32_t status_bits);

/**
 * @brief 取链路统计快照
 *
 * @return const HostLink_Stats_t * 统计快照地址
 */
const HostLink_Stats_t *HostLink_GetStats(void);

#ifdef __cplusplus
}
#endif
