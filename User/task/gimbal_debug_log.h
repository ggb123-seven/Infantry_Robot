/*
 * 云台调试记录接口
 *
 * 按 500 Hz 控制周期把 yaw 角度指令、角度、速度目标、角速度与输出电流写入静态缓冲
 * 供 EmberProbe 分片导出后做速度环与角度环系统辨识，不参与控制计算
 * 缓冲放在 CCM，不占用主 RAM；默认关闭，置 MOTOR_GIMBAL_ENABLE_DEBUG_LOG 为 1 才分配缓冲
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <stdbool.h>
#include <stdint.h>

/* Private define ----------------------------------------------------------- */
/* 记录编译开关，默认关闭；需要片上辨识时置 1，重新构建后生效 */
#ifndef MOTOR_GIMBAL_ENABLE_DEBUG_LOG
#define MOTOR_GIMBAL_ENABLE_DEBUG_LOG (0)
#endif

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
/* 缓冲容量按 500 Hz 计算为 6.4 s，五项 float 共占 64000 字节 CCM */
#define GIMBAL_DEBUG_LOG_CAPACITY (3200U)

/* Exported types ----------------------------------------------------------- */
/* 单周期记录样本，五项取自同一 Control 周期快照 */
typedef struct
{
    float command_deg;        /* 角度指令，单位：度 */
    float angle_deg;          /* IMU 世界系 yaw 角，单位：度 */
    float rate_command_rad_s; /* 速度环目标角速度，含扫频激励，单位：rad/s */
    float speed_rad_s;        /* 世界系 yaw 角速度，单位：rad/s */
    float current_a;          /* yaw 实际输出电流，含扰动注入，单位：A */
} Gimbal_DebugLogSample_t;

/* 缓冲必须放得进 64 kB CCM */
_Static_assert(sizeof(Gimbal_DebugLogSample_t) * GIMBAL_DEBUG_LOG_CAPACITY <= 64U * 1024U,
               "云台调试记录缓冲超出 CCM 容量");

/* Exported variables ------------------------------------------------------- */
/* 样本缓冲，位于 CCM，上电内容不确定，只有前 gimbal_debug_log_count 项有效 */
extern Gimbal_DebugLogSample_t gimbal_debug_log[GIMBAL_DEBUG_LOG_CAPACITY];
/* 已写入样本数，写 0 可清空；写满后模块自动关闭使能 */
extern volatile uint32_t gimbal_debug_log_count;
/* 记录使能，缓冲写满后由模块自动清零 */
extern volatile bool gimbal_debug_log_enabled;

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 清空已有记录并开始新一轮记录
 *
 * @return 无返回值
 */
void Gimbal_DebugLog_Start(void);

/**
 * @brief 按当前使能状态写入一条周期记录
 *
 * @param command_deg 角度指令，单位：度
 * @param angle_deg IMU 世界系 yaw 角，单位：度
 * @param rate_command_rad_s 速度环目标角速度，单位：rad/s
 * @param speed_rad_s 世界系 yaw 角速度，单位：rad/s
 * @param current_a yaw 实际输出电流，单位：A
 * @return 无返回值
 */
void Gimbal_DebugLog_Push(float command_deg, float angle_deg, float rate_command_rad_s, float speed_rad_s,
                          float current_a);
#endif

#ifdef __cplusplus
}
#endif
