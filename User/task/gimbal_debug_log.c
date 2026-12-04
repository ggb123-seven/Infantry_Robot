/*
 * 云台调试记录实现
 *
 * 只做静态缓冲写入，不加锁不滤波；写满后自动关闭使能，保证最早期数据不被覆盖
 * 样本缓冲放在 CCM；启动代码不初始化 CCM，有效长度以 gimbal_debug_log_count 为准
 * 整个文件受 MOTOR_GIMBAL_ENABLE_DEBUG_LOG 控制
 */

/* Includes ----------------------------------------------------------------- */
#include "task/gimbal_debug_log.h"

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG

/* Exported variables ------------------------------------------------------- */
/*
 * 仅由 CPU 写入、调试器读取，不经过 DMA，可以放在 CCM
 * 段名显式声明为 nobits，末尾 @ 为 ARM 汇编注释，屏蔽编译器追加的 progbits 标志
 * 这样缓冲不会在 Flash 中生成 64 kB 零镜像；链接脚本的 *(.ccmram*) 仍把它归入 CCM
 */
__attribute__((section(".ccmram.gimbal_debug_log,\"aw\",%nobits @")))
Gimbal_DebugLogSample_t gimbal_debug_log[GIMBAL_DEBUG_LOG_CAPACITY];
/* 计数与使能留在主 RAM 的 .bss，上电由启动代码清零 */
volatile uint32_t gimbal_debug_log_count = 0U;
volatile bool gimbal_debug_log_enabled = false;

/* Exported functions ------------------------------------------------------- */
void Gimbal_DebugLog_Start(void)
{
    /* 先关使能再清计数，避免清空过程中写入半轮数据 */
    gimbal_debug_log_enabled = false;
    gimbal_debug_log_count = 0U;
    gimbal_debug_log_enabled = true;
}

void Gimbal_DebugLog_Push(float command_deg, float angle_deg, float rate_command_rad_s, float speed_rad_s,
                          float current_a)
{
    if (!gimbal_debug_log_enabled)
    {
        return;
    }
    const uint32_t index = gimbal_debug_log_count;
    if (index >= GIMBAL_DEBUG_LOG_CAPACITY)
    {
        gimbal_debug_log_enabled = false;
        return;
    }
    gimbal_debug_log[index] = (Gimbal_DebugLogSample_t)
    {
        .command_deg = command_deg,
        .angle_deg = angle_deg,
        .rate_command_rad_s = rate_command_rad_s,
        .speed_rad_s = speed_rad_s,
        .current_a = current_a,
    };
    gimbal_debug_log_count = index + 1U;
}

#endif
