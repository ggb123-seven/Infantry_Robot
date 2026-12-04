/*
 * 云台任务接口
 *
 * 对外暴露云台实例、命令和调试开关，供在线观测与手动控制
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>

#include "module/gimbal.h"
#include "task/gimbal_debug_log.h"

/*
 * 调试说明：gimbal_debug_enabled 为 true 时由 EmberProbe 控制 gimbal_command
 * mode 取 0 停机、1 速度环、2 角度与速度串级
 * 速度目标写 rate_rad_s，固定角度写 angle_deg；遥控在线默认两轴 ANGLE，失联或异常时 RELAX
 */
/* 云台实例，config 可在运行中修改 */
extern Gimbal_t gimbal;
/* 遥控每周期更新，调试模式由 EmberProbe 写入 */
extern Gimbal_Command_t gimbal_command;
/* 为 true 时跳过遥控输入，由 gimbal_command 直接控制 */
extern volatile bool gimbal_debug_enabled;
/* 遥控速度环使能，仅遥控链路生效 */
extern volatile bool gimbal_remote_speed_loop_enabled;
/* 遥控角度环使能，仅遥控链路生效 */
extern volatile bool gimbal_remote_angle_loop_enabled;
#if MOTOR_GIMBAL_ENABLE_SINE_TEST
/* 正弦测试及其角速度前馈使能 */
extern volatile bool gimbal_sine_test_enabled;
extern volatile bool gimbal_sine_feedforward_enabled;
#endif

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
/*
 * 速度环扫频说明：仅在 gimbal_debug_enabled 为 true 时可用
 * 写 gimbal_sweep_start = 1 启动，任务清空日志并接管 gimbal_command，两轴切到 SPEED
 * yaw 速度目标为带淡入淡出的对数扫频余弦，pitch 速度目标为 0
 * 完成、越界、轴退出运行或退出调试模式时立即切到 RELAX，并在 gimbal_sweep_stop_reason 记录原因
 * 运行中写 gimbal_sweep_start = 0 视为手动终止
 */

/* 扫频运行状态 */
typedef enum
{
    GIMBAL_SWEEP_IDLE = 0, /* 未启动 */
    GIMBAL_SWEEP_RUNNING,  /* 正在扫频 */
    GIMBAL_SWEEP_DONE,     /* 正常完成 */
    GIMBAL_SWEEP_ABORTED,  /* 被保护或手动终止 */
} Gimbal_SweepStatus_t;

/* 扫频结束原因 */
typedef enum
{
    GIMBAL_SWEEP_STOP_NONE = 0,         /* 尚未结束 */
    GIMBAL_SWEEP_STOP_COMPLETED,        /* 扫频时间到 */
    GIMBAL_SWEEP_STOP_USER,             /* 运行中手动清除启动标志 */
    GIMBAL_SWEEP_STOP_DEBUG_EXIT,       /* 退出调试模式 */
    GIMBAL_SWEEP_STOP_ANGLE_LIMIT,      /* yaw 偏离起点超过限值 */
    GIMBAL_SWEEP_STOP_AXIS_NOT_RUNNING, /* yaw 退出运行状态 */
    GIMBAL_SWEEP_STOP_ANGLE_INVALID,    /* yaw 角度为非数值 */
    GIMBAL_SWEEP_STOP_INVALID_CONFIG,   /* 扫频参数非法，未启动 */
    GIMBAL_SWEEP_STOP_NOT_DEBUG,        /* 未处于调试模式，未启动 */
    GIMBAL_SWEEP_STOP_OUTPUT_FAILED,    /* 输出邮箱发布失败 */
} Gimbal_SweepStopReason_t;

/* 扫频参数，仅在启动时校验并锁存，运行中修改不影响本轮 */
typedef struct
{
    float amplitude_rad_s; /* 速度激励幅值，单位：rad/s，取值 (0, 2] */
    float start_hz;        /* 起始频率，单位：Hz */
    float end_hz;          /* 终止频率，单位：Hz，须大于起始频率且不超过控制频率的 1/4 */
    float duration_s;      /* 扫频总时长，含淡入淡出，单位：s，不超过日志容量对应时长 */
    float fade_s;          /* 淡入与淡出各自时长，单位：s，两段之和须小于总时长 */
    float angle_limit_deg; /* yaw 相对起点的最大偏离，单位：度，超出立即停机 */
} Gimbal_SweepConfig_t;

/* 扫频启动标志，写 1 启动，结束后由任务清零 */
extern volatile bool gimbal_sweep_start;
/* 扫频参数，默认 0.5–40 Hz、0.6 rad/s、6.0 s、淡入淡出各 0.4 s、限位 18 度 */
extern Gimbal_SweepConfig_t gimbal_sweep_config;
/* 扫频运行状态 */
extern volatile Gimbal_SweepStatus_t gimbal_sweep_status;
/* 扫频结束原因 */
extern volatile Gimbal_SweepStopReason_t gimbal_sweep_stop_reason;
/* 本轮已运行时长，单位：s */
extern volatile float gimbal_sweep_elapsed_s;
/* yaw 扫频起点角度，单位：度 */
extern volatile float gimbal_sweep_start_angle_deg;

/*
 * yaw 电流扰动注入，单位：A，限幅 ±1 A
 * 仅在调试模式且 yaw 运行时叠加到输出，退出调试模式时由任务自动清零
 */
extern volatile float gimbal_yaw_disturbance_current_a;
#endif

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 初始化云台模块并周期执行反馈读取、控制计算和电流发布
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_motor_gimbal(void *argument);

#ifdef __cplusplus
}
#endif
