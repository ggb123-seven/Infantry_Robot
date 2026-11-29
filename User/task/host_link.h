/*
 * 上位机通信任务接口
 *
 * 周期上报机器人状态帧，并在同一任务内维护链路在线状态
 * 下行命令的帧解析由控制台任务在 USB 接收路径上喂入，避免两个任务争抢接收端点
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported constants ------------------------------------------------------- */
/* 状态帧上报频率，与上位机侧发布频率一致，单位：Hz */
#define HOST_LINK_FREQ_HZ (100U)

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 运行上位机通信任务
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_host_link(void *argument);

#ifdef __cplusplus
}
#endif
