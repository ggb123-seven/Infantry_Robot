/*
 * 上位机通信任务实现
 *
 * 控制链：链路统计与在线状态 -> 组合状态位 -> 打包状态帧 -> USB 虚拟串口发送
 * 下行命令不在此任务读取，由控制台任务在接收路径上喂给 device 层，命令生效由模块层决定
 */

/* Includes ----------------------------------------------------------------- */
#include "task/host_link.h"

#include <stdint.h>

#include "bsp/usb.h"
#include "component/frame_protocol.h"
#include "device/host_link.h"
#include "task/user_task.h"

/* Private define ----------------------------------------------------------- */
/* 一个控制周期对应的内核节拍，须整除节拍频率，单位：tick */
#define HOST_LINK_PERIOD_TICK (osKernelGetTickFreq() / HOST_LINK_FREQ_HZ)

/* Private typedef ---------------------------------------------------------- */
/* 任务阶段，显式区分初始化与周期上报，便于后续插入握手流程 */
typedef enum
{
    HOST_LINK_STAGE_INIT = 0, /* 初始化链路与帧解析器 */
    HOST_LINK_STAGE_REPORT,   /* 周期上报状态帧 */
} HostLink_Stage_t;

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 运行上位机通信任务
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_host_link(void *argument)
{
    (void)argument;
    static uint8_t frame[FRAME_PROTOCOL_MAX_LEN];
    HostLink_Stage_t stage = HOST_LINK_STAGE_INIT;
    uint32_t tick = osKernelGetTickCount();

    while (1)
    {
        tick += HOST_LINK_PERIOD_TICK;

        switch (stage)
        {
            case HOST_LINK_STAGE_INIT:
                /* 清空链路状态后进入周期上报 */
                HostLink_Init();
                stage = HOST_LINK_STAGE_REPORT;
                break;

            case HOST_LINK_STAGE_REPORT:
            {
                /* 按当前时间判定上位机在线状态，失联即撤销命令快照 */
                const uint32_t now_ms = (uint32_t)osKernelGetTickCount();
                HostLink_Update(now_ms);

                /* 组合状态位：初始化结果、上位机在线、遥测未接入 */
                uint32_t status_bits = HOST_LINK_STATUS_TELEMETRY_STALE;
                if (task_runtime.init_status == TASK_INIT_OK)
                {
                    status_bits |= HOST_LINK_STATUS_INIT_DONE;
                }
                if (HostLink_GetStats()->online)
                {
                    status_bits |= HOST_LINK_STATUS_HOST_ONLINE;
                }

                /* 打包并提交一帧，端点忙时由 BSP 层重试，失败不阻塞下一周期 */
                const uint16_t length = HostLink_PackState(frame, (uint16_t)sizeof(frame), now_ms, status_bits);
                if (length > 0U)
                {
                    (void)BSP_USB_Write(frame, length);
                }
                break;
            }

            default:
                /* 非法状态回到初始化，保证链路可恢复 */
                stage = HOST_LINK_STAGE_INIT;
                break;
        }

        osDelayUntil(tick);
    }
}
