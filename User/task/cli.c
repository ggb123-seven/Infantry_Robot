/*
 * 虚拟串口控制台任务
 *
 * 从 USB 虚拟串口逐字符读入命令行，执行结果原路打印
 * 命令解析与 help 列表由 FreeRTOS_CLI 负责，本文件只注册命令并驱动读写循环
 */

/* Includes ----------------------------------------------------------------- */
#include "task/cli.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bsp/usb.h"
#include "component/FreeRTOS_CLI.h"
#include "device/host_link.h"
#include "module/config.h"
#include "task/host_link.h"
#include "task/user_task.h"

/* Private define ----------------------------------------------------------- */
/* 单条命令行最大字符数，含结尾的空字符 */
#define CLI_MAX_INPUT_LENGTH (64U)

/* 控制台提示符 */
#define CLI_PROMPT "rm>"

/* Private typedef ---------------------------------------------------------- */
/* stats 命令输出的任务表项 */
typedef struct
{
    const char *name;           /* 任务名 */
    const osThreadId_t *handle; /* 运行时任务句柄地址 */
} CLI_TaskItem_t;

/* Private function --------------------------------------------------------- */
static const char *CLI_TaskStateName(osThreadState_t state);
static void CLI_FormatHundredths(char *out_buffer, size_t len, const char *label, float value);
static BaseType_t Command_Stats(char *out_buffer, size_t len, const char *command_string);
static BaseType_t Command_Config(char *out_buffer, size_t len, const char *command_string);
static BaseType_t Command_Link(char *out_buffer, size_t len, const char *command_string);

/* Private variables ------------------------------------------------------- */
static const char *const cli_welcome_message =
    "\r\n"
    "---------------------------------------------------------\r\n"
    " Infantry_Robot console - type 'help' to list commands\r\n"
    "---------------------------------------------------------\r\n"
    "\r\n";

/* 输出顺序即任务创建顺序，句柄为空表示该任务未创建 */
static const CLI_TaskItem_t cli_task_table[] =
{
    {"ins", &task_runtime.thread.ins},
    {"can", &task_runtime.thread.can},
    {"motor_chassis", &task_runtime.thread.motor_chassis},
    {"motor_gimbal", &task_runtime.thread.motor_gimbal},
    {"motor_shoot", &task_runtime.thread.motor_shoot},
    {"motor_trigger", &task_runtime.thread.motor_trigger},
    {"dr16", &task_runtime.thread.dr16},
    {"cli", &task_runtime.thread.cli},
};

/* 命令表，注册顺序决定 help 的显示顺序 */
static const CLI_Command_Definition_t command_table[] =
{
    {
        "stats",
        "\r\nstats:\r\n Show task state, priority, stack free and heap usage\r\n\r\n",
        Command_Stats,
        0,
    },
    {
        "config",
        "\r\nconfig:\r\n Show chassis and gimbal default configuration\r\n\r\n",
        Command_Config,
        0,
    },
    {
        "link",
        "\r\nlink:\r\n Show host link state, frame counters and last command\r\n\r\n",
        Command_Link,
        0,
    },
};

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 运行虚拟串口控制台任务
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_cli(void *argument)
{
    (void)argument;
    static char input[CLI_MAX_INPUT_LENGTH];
    static uint8_t packet[BSP_USB_MAX_RX_LEN];
    char *output = FreeRTOS_CLIGetOutputBuffer();
    uint16_t index = 0U;
    BaseType_t processing = pdFALSE;
    bool activated = false;

    /* 注册全部命令，注册失败的检查由 FreeRTOS_CLI 内部断言完成 */
    const size_t command_count = sizeof(command_table) / sizeof(command_table[0]);
    for (size_t i = 0U; i < command_count; i++)
    {
        (void)FreeRTOS_CLIRegisterCommand(&command_table[i]);
    }

    /* 先要求回车，避免上电过程中的杂散数据被当作命令行 */
    (void)BSP_USB_Printf("Please press ENTER to activate this console.\r\n");

    while (1)
    {
        /* 绑定本任务并挂载接收端点，收到数据后唤醒 */
        (void)BSP_USB_ReadyReceive(osThreadGetId());
        (void)osThreadFlagsWait(SIGNAL_BSP_USB_BUF_RECV, osFlagsWaitAll, osWaitForever);

        /* 按长度取走整包数据，二进制帧与文本命令在这里分流 */
        const uint16_t length = BSP_USB_ReadPacket(packet, (uint16_t)sizeof(packet));
        if (length == 0U)
        {
            continue;
        }

        if (HostLink_IsFrameData(packet[0]))
        {
            /* 帧数据交给链路层解析，不进入文本状态机，因此不产生任何回显 */
            (void)HostLink_Feed(packet, length, (uint32_t)osKernelGetTickCount());
            continue;
        }

        for (uint16_t offset = 0U; offset < length; offset++)
        {
            const char rx_char = (char)packet[offset];

            /* 激活前只认回车，其余输入直接丢弃 */
            if (activated == false)
            {
                if ((rx_char == '\n') || (rx_char == '\r'))
                {
                    (void)BSP_USB_Printf("%c", rx_char);
                    (void)BSP_USB_Printf(cli_welcome_message);
                    (void)BSP_USB_Printf(CLI_PROMPT);
                    activated = true;
                }
                continue;
            }

            if ((rx_char >= 32) && (rx_char <= 126))
            {
                /* 可显示字符原样回显并存入输入缓冲，缓冲满后不再接收 */
                if (index < (CLI_MAX_INPUT_LENGTH - 1U))
                {
                    (void)BSP_USB_Printf("%c", rx_char);
                    input[index] = rx_char;
                    index++;
                }
            }
            else if ((rx_char == '\n') || (rx_char == '\r'))
            {
                /* 回车表示命令结束，重复执行直到命令返回 pdFALSE */
                (void)BSP_USB_Printf("\r\n");
                if (index > 0U)
                {
                    do
                    {
                        /* 解析并执行一条命令，输出缓冲由 FreeRTOS_CLI 持有 */
                        processing = FreeRTOS_CLIProcessCommand(input, output, configCOMMAND_INT_MAX_OUTPUT_SIZE);
                        (void)BSP_USB_Printf(output);
                        memset(output, 0, strlen(output));
                    } while (processing != pdFALSE);

                    index = 0U;
                    memset(input, 0, sizeof(input));
                }
                (void)BSP_USB_Printf(CLI_PROMPT);
            }
            else if ((rx_char == '\b') || (rx_char == 0x7F))
            {
                /* 退格键删除一个已输入字符 */
                if (index > 0U)
                {
                    (void)BSP_USB_Printf("%c", rx_char);
                    index--;
                    input[index] = 0;
                }
            }
        }
    }
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 把 CMSIS-RTOS2 任务状态转换为短名称
 *
 * @param state 任务状态
 * @return const char * 状态短名称
 */
static const char *CLI_TaskStateName(osThreadState_t state)
{
    switch (state)
    {
        case osThreadRunning:
            return "running";

        case osThreadReady:
            return "ready";

        case osThreadBlocked:
            return "blocked";

        case osThreadTerminated:
            return "terminated";

        case osThreadInactive:
            return "inactive";

        default:
            return "error";
    }
}

/**
 * @brief 按两位小数格式化浮点配置值，避免依赖浮点打印
 *
 * @param out_buffer 输出缓冲
 * @param len 可用于写入的字节数
 * @param label 配置项名称
 * @param value 配置值
 * @return 无返回值
 */
static void CLI_FormatHundredths(char *out_buffer, size_t len, const char *label, float value)
{
    const int32_t scaled = (int32_t)(value * 100.0f);
    const int32_t magnitude = (scaled < 0) ? -scaled : scaled;
    (void)snprintf(out_buffer, len, "%-28s : %s%d.%02d\r\n", label, (scaled < 0) ? "-" : "",
                   (int)(magnitude / 100), (int)(magnitude % 100));
}

/**
 * @brief 打印任务状态、优先级、剩余栈与堆使用情况
 *
 * @param out_buffer 输出缓冲
 * @param len 输出缓冲可用字节数
 * @param command_string 命令行原文，本命令不使用参数
 * @return BaseType_t 还有内容需要返回时返回 pdPASS
 */
static BaseType_t Command_Stats(char *out_buffer, size_t len, const char *command_string)
{
    static uint8_t stage = 0U;
    static uint32_t index = 0U;
    (void)command_string;
    len -= 1U;

    const uint32_t task_count = sizeof(cli_task_table) / sizeof(cli_task_table[0]);
    switch (stage)
    {
        case 0:
        {
            /* 表头只输出一次 */
            (void)snprintf(out_buffer, len, "\r\n%-14s %-11s %-5s %-11s\r\n", "Task", "State", "Prio",
                           "StackFree");
            stage = 1U;
            index = 0U;
            return pdPASS;
        }

        case 1:
        {
            /* 每行输出一个任务，句柄为空表示初始化阶段未创建 */
            while ((index < task_count) && (*cli_task_table[index].handle == NULL))
            {
                index++;
            }
            if (index >= task_count)
            {
                stage = 2U;
                return pdPASS;
            }

            const osThreadId_t handle = *cli_task_table[index].handle;
            (void)snprintf(out_buffer, len, "%-14s %-11s %-5d %-11lu\r\n", cli_task_table[index].name,
                           CLI_TaskStateName(osThreadGetState(handle)), (int)osThreadGetPriority(handle),
                           (unsigned long)osThreadGetStackSpace(handle));
            index++;
            return pdPASS;
        }

        case 2:
            /* 堆使用情况，用于确认静态任务表与动态队列的余量 */
            (void)snprintf(out_buffer, len, "\r\nHeap total(B):%d free(B):%lu\r\n", (int)configTOTAL_HEAP_SIZE,
                           (unsigned long)xPortGetFreeHeapSize());
            stage = 3U;
            return pdPASS;

        default:
            stage = 0U;
            (void)snprintf(out_buffer, len, "\r\n");
            return pdFALSE;
    }
}

/**
 * @brief 打印底盘与云台的默认配置
 *
 * @param out_buffer 输出缓冲
 * @param len 输出缓冲可用字节数
 * @param command_string 命令行原文，本命令不使用参数
 * @return BaseType_t 还有内容需要返回时返回 pdPASS
 */
static BaseType_t Command_Config(char *out_buffer, size_t len, const char *command_string)
{
    static uint8_t stage = 0U;
    (void)command_string;
    len -= 1U;

    switch (stage)
    {
        case 0:
            (void)snprintf(out_buffer, len, "\r\n------------------Config------------------\r\n");
            stage = 1U;
            return pdPASS;

        case 1:
            (void)snprintf(out_buffer, len, "%-28s : %d rpm\r\n", "chassis.max_wheel_speed_rpm",
                           (int)chassis_config.max_wheel_speed_rpm);
            stage = 2U;
            return pdPASS;

        case 2:
            (void)snprintf(out_buffer, len, "%-28s : %d rpm/s\r\n", "chassis.wheel_accel_rpm_s",
                           (int)chassis_config.wheel_accel_rpm_s);
            stage = 3U;
            return pdPASS;

        case 3:
            CLI_FormatHundredths(out_buffer, len, "chassis.max_current_a", chassis_config.max_current_a);
            stage = 4U;
            return pdPASS;

        case 4:
            CLI_FormatHundredths(out_buffer, len, "gimbal.feedback_timeout_s", gimbal_config.feedback_timeout_s);
            stage = 5U;
            return pdPASS;

        case 5:
            CLI_FormatHundredths(out_buffer, len, "gimbal.imu_timeout_s", gimbal_config.imu_timeout_s);
            stage = 6U;
            return pdPASS;

        case 6:
            CLI_FormatHundredths(out_buffer, len, "gimbal.yaw_friction_current_a",
                                 gimbal_config.yaw_friction_current_a);
            stage = 7U;
            return pdPASS;

        case 7:
            CLI_FormatHundredths(out_buffer, len, "gimbal.pitch_gravity_current_a",
                                 gimbal_config.pitch_gravity_current_a);
            stage = 8U;
            return pdPASS;

        case 8:
            (void)snprintf(out_buffer, len, "%-28s : %d deg\r\n", "gimbal.pitch_gravity_angle_deg",
                           (int)gimbal_config.pitch_gravity_angle_deg);
            stage = 9U;
            return pdPASS;

        default:
            stage = 0U;
            (void)snprintf(out_buffer, len, "\r\n");
            return pdFALSE;
    }
}

/**
 * @brief 输出上位机链路状态，分多段返回以适配 CLI 输出缓冲
 *
 * @param out_buffer 输出缓冲
 * @param len 输出缓冲容量，单位：字节
 * @param command_string 用户输入的命令行，本命令不使用
 * @return BaseType_t 还有后续输出返回 pdPASS，结束返回 pdFALSE
 */
static BaseType_t Command_Link(char *out_buffer, size_t len, const char *command_string)
{
    static uint8_t stage = 0U;
    (void)command_string;

    const HostLink_Stats_t *stats = HostLink_GetStats();
    const HostLink_Command_t *command = HostLink_GetCommand();
    const uint32_t age_ms = (uint32_t)osKernelGetTickCount() - stats->last_rx_ms;

    switch (stage)
    {
        case 0:
            (void)snprintf(out_buffer, len, "\r\nlink:\r\n");
            stage = 1U;
            return pdPASS;

        case 1:
            (void)snprintf(out_buffer, len, "%-28s : %s\r\n", "online", stats->online ? "yes" : "no");
            stage = 2U;
            return pdPASS;

        case 2:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "rx_frames", (unsigned)stats->rx_frames);
            stage = 3U;
            return pdPASS;

        case 3:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "rx_errors", (unsigned)stats->rx_errors);
            stage = 4U;
            return pdPASS;

        case 4:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "tx_frames", (unsigned)stats->tx_frames);
            stage = 5U;
            return pdPASS;

        case 5:
            /* 从未收到命令帧时年龄无意义，直接标注未收到 */
            if (stats->rx_frames == 0U)
            {
                (void)snprintf(out_buffer, len, "%-28s : none\r\n", "last_rx_age_ms");
            }
            else
            {
                (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "last_rx_age_ms", (unsigned)age_ms);
            }
            stage = 6U;
            return pdPASS;

        case 6:
            (void)snprintf(out_buffer, len, "%-28s : %s\r\n", "command", HostLink_HasCommand() ? "active" : "stale");
            stage = 7U;
            return pdPASS;

        case 7:
            (void)snprintf(out_buffer, len, "%-28s : %d %d %d\r\n", "cmd.vx vy wz", (int)command->vx_mmps,
                           (int)command->vy_mmps, (int)command->wz_mradps);
            stage = 8U;
            return pdPASS;

        case 8:
            (void)snprintf(out_buffer, len, "%-28s : %d %d\r\n", "cmd.yaw pitch", (int)command->yaw_cdeg,
                           (int)command->pitch_cdeg);
            stage = 9U;
            return pdPASS;

        case 9:
            (void)snprintf(out_buffer, len, "%-28s : %u %u 0x%02X\r\n", "cmd.chassis fire flags",
                           (unsigned)command->chassis_mode, (unsigned)command->fire_mode, (unsigned)command->flags);
            stage = 10U;
            return pdPASS;

        case 10:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "period_late", (unsigned)Task_HostLinkPeriodLate());
            stage = 11U;
            return pdPASS;

        case 11:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "tx_max_tick", (unsigned)Task_HostLinkTxMaxTick());
            stage = 12U;
            return pdPASS;

        case 12:
            (void)snprintf(out_buffer, len, "%-28s : %u\r\n", "tx_fail", (unsigned)Task_HostLinkTxFail());
            stage = 13U;
            return pdPASS;

        default:
            stage = 0U;
            (void)snprintf(out_buffer, len, "\r\n");
            return pdFALSE;
    }
}
