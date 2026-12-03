/*
 * 任务运行时对象定义
 *
 * 定义静态任务栈、控制块和任务属性，避免占用 FreeRTOS 动态堆
 */

#include "task/user_task.h"

#include "task.h"

Task_Runtime_t task_runtime;

/* Private macro ------------------------------------------------------------ */
/*
 * 定义静态任务的控制块与栈，符号名分别为 <task>_task_control_block 与 <task>_task_stack
 * StackType_t 数组按 8 字节对齐，满足 Cortex-M4F 的任务栈对齐要求
 */
#define USER_TASK_STATIC_STORAGE(task, stack_bytes)                                         \
    static StaticTask_t task##_task_control_block;                                          \
    static StackType_t task##_task_stack[(stack_bytes) / sizeof(StackType_t)] __ALIGNED(8)

/* 生成使用上述静态存储的任务属性，任务名与 task 参数一致 */
#define USER_TASK_STATIC_ATTR(task, prio)                 \
    {                                                     \
        .name = #task,                                    \
        .priority = (prio),                               \
        .cb_mem = &task##_task_control_block,             \
        .cb_size = sizeof(task##_task_control_block),     \
        .stack_mem = task##_task_stack,                   \
        .stack_size = sizeof(task##_task_stack),          \
    }

/* Private variables -------------------------------------------------------- */
/*
 * 遥控、云台、摩擦轮、拨弹、控制台与上位机通信任务使用静态存储
 * 避免耗尽 15360 字节的 FreeRTOS 动态堆
 */
USER_TASK_STATIC_STORAGE(dr16, 1024U);              /* DR16 任务 */
USER_TASK_STATIC_STORAGE(motor_gimbal, 3072U);      /* 云台任务 */
USER_TASK_STATIC_STORAGE(motor_shoot, 1024U);       /* 摩擦轮任务 */
USER_TASK_STATIC_STORAGE(motor_trigger, 1024U);     /* 拨弹任务 */
USER_TASK_STATIC_STORAGE(cli, 2048U);               /* 控制台任务 */
USER_TASK_STATIC_STORAGE(host_link, 1024U);         /* 上位机通信任务 */

/* Exported constants ------------------------------------------------------- */
/* 初始化任务：实时优先级，栈 2048 字节 */
const osThreadAttr_t attr_init =
{
    .name = "Task_Init",
    .priority = osPriorityRealtime,
    .stack_size = 2048U,
};

/* CAN 任务：500 Hz，高于普通优先级，栈 1024 字节 */
const osThreadAttr_t attr_can =
{
    .name = "can",
    .priority = osPriorityAboveNormal,
    .stack_size = 256U * 4U,
};

/* 底盘任务：500 Hz，普通优先级，栈 1024 字节 */
const osThreadAttr_t attr_motor_chassis =
{
    .name = "motor_chassis",
    .priority = osPriorityNormal,
    .stack_size = 256U * 4U,
};

/* INS 任务：1000 Hz，高于普通优先级，栈 2048 字节 */
const osThreadAttr_t attr_ins =
{
    .name = "INS",
    .priority = osPriorityAboveNormal,
    .stack_size = 512U * 4U,
};

/* DR16 任务：高于普通优先级，静态栈 1024 字节 */
const osThreadAttr_t attr_dr16 = USER_TASK_STATIC_ATTR(dr16, osPriorityAboveNormal);

/* 云台任务：500 Hz，普通优先级，静态栈 3072 字节 */
const osThreadAttr_t attr_motor_gimbal = USER_TASK_STATIC_ATTR(motor_gimbal, osPriorityNormal);

/* 摩擦轮任务：500 Hz，普通优先级，静态栈 1024 字节 */
const osThreadAttr_t attr_motor_shoot = USER_TASK_STATIC_ATTR(motor_shoot, osPriorityNormal);

/* 拨弹任务：500 Hz，普通优先级，静态栈 1024 字节 */
const osThreadAttr_t attr_motor_trigger = USER_TASK_STATIC_ATTR(motor_trigger, osPriorityNormal);

/* 虚拟串口控制台任务：事件驱动，普通优先级，静态栈 2048 字节 */
const osThreadAttr_t attr_cli = USER_TASK_STATIC_ATTR(cli, osPriorityNormal);

/* 上位机通信任务：100 Hz 上报状态帧，普通优先级，静态栈 1024 字节 */
const osThreadAttr_t attr_host_link = USER_TASK_STATIC_ATTR(host_link, osPriorityNormal);
