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

/* Private variables -------------------------------------------------------- */
static uint32_t host_link_period_late = 0U; /* 周期超期重锚次数，累计值 */
static uint32_t host_link_tx_max_tick = 0U; /* 单帧写入最大耗时，单位：tick */
static uint32_t host_link_tx_fail = 0U;     /* 帧写入失败次数，累计值 */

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
    uint32_t deadline = osKernelGetTickCount();

    while (1)
    {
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

                /* 打包并提交一帧，端点忙时由 BSP 层重试；写入耗时用于核对周期余量 */
                const uint16_t length = HostLink_PackState(frame, (uint16_t)sizeof(frame), now_ms, status_bits);
                if (length > 0U)
                {
                    const uint32_t write_start = osKernelGetTickCount();
                    const int8_t write_result = BSP_USB_Write(frame, length);
                    const uint32_t write_tick = (uint32_t)osKernelGetTickCount() - write_start;
                    if (write_tick > host_link_tx_max_tick)
                    {
                        host_link_tx_max_tick = write_tick;
                    }
                    if (write_result != BSP_OK)
                    {
                        host_link_tx_fail++;
                    }
                }
                break;
            }

            default:
                /* 非法状态回到初始化，保证链路可恢复 */
                stage = HOST_LINK_STAGE_INIT;
                break;
        }

        /* 基准只前进一个周期；本轮已越过基准说明被阻塞过，重锚到当前时刻并跳过错过的节拍，不连续补发 */
        deadline += HOST_LINK_PERIOD_TICK;
        const uint32_t now_tick = osKernelGetTickCount();
        if ((int32_t)(deadline - now_tick) <= 0)
        {
            host_link_period_late++;
            deadline = now_tick + HOST_LINK_PERIOD_TICK;
        }
        osDelayUntil(deadline);
    }
}

/**
 * @brief 查询状态帧周期超期重锚次数
 *
 * @return uint32_t 累计超期轮次
 */
uint32_t Task_HostLinkPeriodLate(void)
{
    return host_link_period_late;
}

/**
 * @brief 查询单次状态帧写入的最大耗时
 *
 * @return uint32_t 最大耗时，单位：tick
 */
uint32_t Task_HostLinkTxMaxTick(void)
{
    return host_link_tx_max_tick;
}

/**
 * @brief 查询状态帧写入失败次数
 *
 * @return uint32_t 累计失败次数
 */
uint32_t Task_HostLinkTxFail(void)
{
    return host_link_tx_fail;
}
