/*
 * 业务任务装配
 *
 * 按依赖顺序初始化模块并创建业务任务与消息队列
 * 全部对象就绪后解锁调度器，失败时回收已创建对象并退出
 */

/* Includes ----------------------------------------------------------------- */
#include "task/user_task.h"

#include "device/can_devices.h"
#include "device/dr16.h"
#include "module/gimbal.h"
#include "module/trigger.h"
#include "task/can_task.h"
#include "task/cli.h"
#include "task/dr16_task.h"
#include "task/host_link.h"
#include "task/ins_task.h"
#include "task/motor_chassis.h"
#include "task/motor_gimbal.h"
#include "task/motor_shoot.h"
#include "task/motor_trigger.h"

#include <stdbool.h>
#include <stddef.h>

/* Private typedef ---------------------------------------------------------- */
/* 邮箱创建项，容量固定为 1，只保留最新值 */
typedef struct
{
    osMessageQueueId_t *handle;          /* 句柄在运行时对象中的位置 */
    uint32_t msg_size;                   /* 单条消息大小，单位：字节 */
    Task_InitStatus_t fail_status;       /* 创建失败时记录的初始化状态 */
} Task_InitMsgq_t;

/* 任务创建项 */
typedef struct
{
    osThreadId_t *handle;                /* 句柄在运行时对象中的位置 */
    osThreadFunc_t func;                 /* 任务入口 */
    const osThreadAttr_t *attr;          /* 任务属性 */
    Task_InitStatus_t fail_status;       /* 创建失败时记录的初始化状态 */
} Task_InitThread_t;

/* Private macro ------------------------------------------------------------ */
#define TASK_INIT_COUNT(array) (sizeof(array) / sizeof((array)[0]))

/* 邮箱项：name 为 task_runtime.msgq 中的字段名，type 为消息类型 */
#define TASK_INIT_MSGQ(name, type, status) {&task_runtime.msgq.name, sizeof(type), (status)}

/* 任务项：name 同时对应 task_runtime.thread 中的字段名和 attr_ 前缀的任务属性 */
#define TASK_INIT_THREAD(name, entry, status) {&task_runtime.thread.name, (entry), &attr_##name, (status)}

/* Private variables -------------------------------------------------------- */
/* 邮箱按表中顺序创建，全部先于消费者任务就绪 */
static const Task_InitMsgq_t task_init_msgq[] =
{
    /* 遥控状态邮箱先于 DR16 任务创建，云台使用独立遥控邮箱，避免与底盘争抢同一条消息 */
    TASK_INIT_MSGQ(dr16_state, DR16_State_t, TASK_INIT_DR16_MAILBOX_FAILED),
    TASK_INIT_MSGQ(dr16_gimbal_state, DR16_State_t, TASK_INIT_DR16_GIMBAL_MAILBOX_FAILED),
    /* CAN 反馈与命令邮箱供底盘和 CAN 任务配对使用 */
    TASK_INIT_MSGQ(can_feedback, CANDevices_Snapshot_t, TASK_INIT_CAN_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(can_command, CANDevices_Command_t, TASK_INIT_CAN_COMMAND_MAILBOX_FAILED),
    /* 两轴反馈、云台输出与惯性快照，姿态和角速度共用邮箱，避免云台读到不同周期的数据 */
    TASK_INIT_MSGQ(gimbal_yaw_feedback, MOTOR_RM_Feedback_t, TASK_INIT_GIMBAL_YAW_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(gimbal_pitch_feedback, MOTOR_RM_Feedback_t, TASK_INIT_GIMBAL_PITCH_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(gimbal_output, Gimbal_Output_t, TASK_INIT_GIMBAL_OUTPUT_MAILBOX_FAILED),
    TASK_INIT_MSGQ(gimbal_imu, Gimbal_ImuFeedback_t, TASK_INIT_GIMBAL_IMU_MAILBOX_FAILED),
    /* 底盘在线状态与小陀螺状态共用邮箱，底盘另外独占一份 yaw 反馈，避免与云台争抢 */
    TASK_INIT_MSGQ(chassis_gimbal, Gimbal_ChassisState_t, TASK_INIT_CHASSIS_GIMBAL_MAILBOX_FAILED),
    TASK_INIT_MSGQ(chassis_yaw_feedback, MOTOR_RM_Feedback_t, TASK_INIT_CHASSIS_YAW_FEEDBACK_MAILBOX_FAILED),
    /* 三路电机反馈与两个模块的命令、输出使用独立邮箱 */
    TASK_INIT_MSGQ(shoot_fric1_feedback, MOTOR_RM_Feedback_t, TASK_INIT_SHOOT_FRIC1_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(shoot_fric2_feedback, MOTOR_RM_Feedback_t, TASK_INIT_SHOOT_FRIC2_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(trigger_feedback, MOTOR_RM_Feedback_t, TASK_INIT_TRIGGER_FEEDBACK_MAILBOX_FAILED),
    TASK_INIT_MSGQ(shoot_command, Shoot_Command_t, TASK_INIT_SHOOT_COMMAND_MAILBOX_FAILED),
    TASK_INIT_MSGQ(trigger_command, DR16_State_t, TASK_INIT_TRIGGER_COMMAND_MAILBOX_FAILED),
    TASK_INIT_MSGQ(shoot_output, Shoot_Output_t, TASK_INIT_SHOOT_OUTPUT_MAILBOX_FAILED),
    TASK_INIT_MSGQ(trigger_output, Trigger_Output_t, TASK_INIT_TRIGGER_OUTPUT_MAILBOX_FAILED),
};

/*
 * 邮箱就绪后按表中顺序创建业务任务
 * 控制台与上位机通信任务只依赖 USB 虚拟串口，DR16 接收任务最后创建
 */
static const Task_InitThread_t task_init_thread[] =
{
    TASK_INIT_THREAD(ins, INS_Task, TASK_INIT_INS_THREAD_FAILED),
    TASK_INIT_THREAD(can, Task_can, TASK_INIT_CAN_THREAD_FAILED),
    TASK_INIT_THREAD(motor_chassis, Task_motor_chassis, TASK_INIT_MOTOR_THREAD_FAILED),
    TASK_INIT_THREAD(motor_gimbal, Task_motor_gimbal, TASK_INIT_GIMBAL_THREAD_FAILED),
    TASK_INIT_THREAD(motor_shoot, Task_motor_shoot, TASK_INIT_SHOOT_THREAD_FAILED),
    TASK_INIT_THREAD(motor_trigger, Task_motor_trigger, TASK_INIT_TRIGGER_THREAD_FAILED),
    TASK_INIT_THREAD(cli, Task_cli, TASK_INIT_CLI_THREAD_FAILED),
    TASK_INIT_THREAD(host_link, Task_host_link, TASK_INIT_HOST_LINK_THREAD_FAILED),
    TASK_INIT_THREAD(dr16, Task_dr16, TASK_INIT_DR16_THREAD_FAILED),
};

/* Private function --------------------------------------------------------- */
static bool Task_InitCreateObjects(void);
static bool Task_InitModules(void);
static bool Task_InitReleaseObjects(void);

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 装配业务系统并创建任务与消息队列
 *
 * @param argument 任务参数，本任务不使用
 * @return 无返回值
 */
void Task_Init(void *argument)
{
    (void)argument;
    task_runtime.init_status = TASK_INIT_NOT_STARTED;

    /* 初始化需要 RTOS 同步对象的业务模块，必须早于调度器锁定 */
    if (!Task_InitModules())
    {
        osThreadExit();
    }

    /* 锁定任务调度，保证对象创建完成前没有业务任务运行 */
    if (osKernelLock() < 0)
    {
        task_runtime.init_status = TASK_INIT_KERNEL_LOCK_FAILED;
        osThreadExit();
    }

    /* 集中创建 RTOS 对象，任一失败时回收已创建对象 */
    if (!Task_InitCreateObjects())
    {
        if (!Task_InitReleaseObjects())
        {
            task_runtime.init_status = TASK_INIT_CLEANUP_FAILED;
        }

        /* 清理后恢复调度，避免残留的部分业务系统继续启动 */
        if (osKernelUnlock() < 0)
        {
            task_runtime.init_status = TASK_INIT_KERNEL_UNLOCK_FAILED;
        }
        osThreadExit();
    }

    task_runtime.init_status = TASK_INIT_OK;

    /* 全部对象就绪后恢复调度，让业务任务看到一致的运行时状态 */
    if (osKernelUnlock() < 0)
    {
        task_runtime.init_status = TASK_INIT_KERNEL_UNLOCK_FAILED;
    }
    osThreadExit();
}

/**
 * @brief 按依赖顺序创建 RTOS 对象
 *
 * 每创建一个对象前先记录其失败状态，失败时 init_status 停在对应项
 *
 * @return bool 全部对象创建成功时返回 true，否则返回 false
 */
static bool Task_InitCreateObjects(void)
{
    for (size_t i = 0U; i < TASK_INIT_COUNT(task_init_msgq); i++)
    {
        const Task_InitMsgq_t *msgq = &task_init_msgq[i];

        task_runtime.init_status = msgq->fail_status;
        *msgq->handle = osMessageQueueNew(1U, msgq->msg_size, NULL);
        if (*msgq->handle == NULL)
        {
            return false;
        }
    }

    for (size_t i = 0U; i < TASK_INIT_COUNT(task_init_thread); i++)
    {
        const Task_InitThread_t *thread = &task_init_thread[i];

        task_runtime.init_status = thread->fail_status;
        *thread->handle = osThreadNew(thread->func, NULL, thread->attr);
        if (*thread->handle == NULL)
        {
            return false;
        }
    }

    return true;
}

/**
 * @brief 按任务依赖顺序初始化业务模块
 *
 * @return bool 全部业务模块初始化成功时返回 true，否则返回 false
 */
static bool Task_InitModules(void)
{
    /* 先初始化 CAN 设备集合，失败时禁止依赖设备反馈的业务任务启动 */
    task_runtime.init_status = TASK_INIT_CAN_DEVICES_FAILED;
    if (!Task_can_Init())
    {
        return false;
    }

    return true;
}

/**
 * @brief 删除初始化失败前已经创建的全部业务 RTOS 对象
 *
 * @return bool 所有存在的对象均删除成功时返回 true，否则返回 false
 */
static bool Task_InitReleaseObjects(void)
{
    bool success = true;

    /* 先按创建逆序终止尚未获得调度机会的业务任务，再删除其依赖的邮箱 */
    for (size_t i = TASK_INIT_COUNT(task_init_thread); i > 0U; i--)
    {
        osThreadId_t *handle = task_init_thread[i - 1U].handle;

        if (*handle != NULL)
        {
            if (osThreadTerminate(*handle) != osOK)
            {
                success = false;
            }
            *handle = NULL;
        }
    }

    /* 业务任务全部终止后，再按创建逆序回收邮箱 */
    for (size_t i = TASK_INIT_COUNT(task_init_msgq); i > 0U; i--)
    {
        osMessageQueueId_t *handle = task_init_msgq[i - 1U].handle;

        if (*handle != NULL)
        {
            if (osMessageQueueDelete(*handle) != osOK)
            {
                success = false;
            }
            *handle = NULL;
        }
    }

    return success;
}
