/*
 * 云台任务
 *
 * 每周期消费惯性快照、两轴反馈与遥控命令，推进角度速度串级控制
 * 输出两轴电流；发布失败时同步停机，避免零输出期间积分累计
 * 调试记录打开时额外提供 yaw 速度环扫频激励与电流扰动注入，均只在调试模式下生效
 */

#include "task/motor_gimbal.h"

#include <math.h>
#include <stddef.h>

#include "bsp/time.h"
#include "module/cmd.h"
#include "device/dr16.h"
#include "module/config.h"
#include "task/gimbal_debug_log.h"
#include "task/user_task.h"

/* 调试观测与命令入口，声明及使用方式见 motor_gimbal.h */
Gimbal_t gimbal;
Gimbal_Command_t gimbal_command =
{
    .mode = GIMBAL_MODE_RELAX,
};
volatile bool gimbal_debug_enabled = false;
volatile bool gimbal_remote_speed_loop_enabled = true;
volatile bool gimbal_remote_angle_loop_enabled = true;
#if MOTOR_GIMBAL_ENABLE_SINE_TEST
volatile bool gimbal_sine_test_enabled = false;
volatile bool gimbal_sine_feedforward_enabled = true;

#endif

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
/* 扫频与扰动注入调试入口，声明及使用方式见 motor_gimbal.h */
volatile bool gimbal_sweep_start = false;
Gimbal_SweepConfig_t gimbal_sweep_config =
{
    .amplitude_rad_s = 0.6f,
    .start_hz = 0.5f,
    .end_hz = 40.0f,
    .duration_s = 6.0f,
    .fade_s = 0.4f,
    .angle_limit_deg = 18.0f,
};
volatile Gimbal_SweepStatus_t gimbal_sweep_status = GIMBAL_SWEEP_IDLE;
volatile Gimbal_SweepStopReason_t gimbal_sweep_stop_reason = GIMBAL_SWEEP_STOP_NONE;
volatile float gimbal_sweep_elapsed_s = 0.0f;
volatile float gimbal_sweep_start_angle_deg = 0.0f;
volatile float gimbal_yaw_disturbance_current_a = 0.0f;

/* Private define ----------------------------------------------------------- */
#define MOTOR_GIMBAL_PI (3.14159265358979f)
/* 扫频速度幅值硬上限，单位：rad/s */
#define MOTOR_GIMBAL_SWEEP_MAX_AMPLITUDE_RAD_S (2.0f)
/* 扫频偏离限值硬上限，单位：度，对应现场要求的 20 度 */
#define MOTOR_GIMBAL_SWEEP_MAX_ANGLE_LIMIT_DEG (20.0f)
/* 启动后等待 yaw 进入运行状态的最长时间，单位：s */
#define MOTOR_GIMBAL_SWEEP_ARM_TIMEOUT_S (0.2f)
/* 扫频总时长上限，单位：s，保证整段激励都落在日志缓冲内 */
#define MOTOR_GIMBAL_SWEEP_MAX_DURATION_S ((float)GIMBAL_DEBUG_LOG_CAPACITY / (float)MOTOR_GIMBAL_FREQ)
/* yaw 扰动电流限幅，单位：A */
#define MOTOR_GIMBAL_DISTURBANCE_MAX_A (1.0f)
#endif

/* 遥控缓存及输入状态仅由云台任务访问，不与 ISR 共享 */
static DR16_State_t remote_cache;
static bool remote_cache_valid;
static Cmd_Gimbal_t remote_command;
/* 底盘状态仅由本任务消费，零初始化对应离线，在线未自旋与在线小陀螺独立表示 */
static Gimbal_ChassisState_t chassis_state_cache;

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
/* 扫频内部状态，仅由云台任务访问 */
static Gimbal_SweepConfig_t sweep_active; /* 启动时锁存的参数 */
static float sweep_log_ratio;             /* ln(终止频率 / 起始频率) */
static float sweep_time_s;                /* 激励段已运行时长，单位：s */
static float sweep_arm_time_s;            /* 等待 yaw 进入运行的时长，单位：s */
static bool sweep_armed;                  /* yaw 已进入运行且起点已锁存 */
#endif

/* Private function --------------------------------------------------------- */
static bool MotorGimbal_ReadFeedback(osMessageQueueId_t queue, MOTOR_RM_Feedback_t *feedback);
static bool MotorGimbal_PublishOutput(const Gimbal_Output_t *output);
#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
static bool MotorGimbal_SweepConfigValid(const Gimbal_SweepConfig_t *config, float max_speed_rad_s);
static float MotorGimbal_SweepRate(float time_s);
static void MotorGimbal_WriteSweepCommand(Gimbal_Mode_t mode, float yaw_rate_rad_s);
static void MotorGimbal_StopSweep(Gimbal_SweepStatus_t status, Gimbal_SweepStopReason_t reason);
static void MotorGimbal_RejectSweep(Gimbal_SweepStopReason_t reason);
static void MotorGimbal_UpdateSweep(bool debug_enabled, float period_s);
static void MotorGimbal_ApplyDisturbance(bool debug_enabled, Gimbal_Output_t *output);
#endif

/* Exported functions ------------------------------------------------------- */
void Task_motor_gimbal(void *argument)
{
    (void)argument;

    const uint32_t tick_frequency = osKernelGetTickFreq();
    const uint32_t delay_tick = tick_frequency / MOTOR_GIMBAL_FREQ;

    /* 等待统一装配完成后初始化云台模块，失败时只发布零电流 */
    osDelay(MOTOR_GIMBAL_INIT_DELAY);
    const bool initialized = Gimbal_Init(&gimbal, &gimbal_config, (float)MOTOR_GIMBAL_FREQ) == 0;
    uint32_t tick = osKernelGetTickCount();
    uint32_t previous_tick = tick - delay_tick;
    while (true)
    {
        /* 按实际调度间隔计算控制周期，错过节拍时由模块拒绝过长周期 */
        const uint32_t now_tick = osKernelGetTickCount();
        const float period_s = (float)(now_tick - previous_tick) / (float)tick_frequency;
        previous_tick = now_tick;
        Gimbal_Output_t output =
        {
            0,
        };

        if (initialized)
        {
            /* 消费完整惯性快照，无新消息时由模块保留源时间并检查帧龄 */
            Gimbal_ImuFeedback_t imu;
            const osMessageQueueId_t imu_queue = task_runtime.msgq.gimbal_imu;
            const bool imu_received = osMessageQueueGet(imu_queue, &imu, NULL, 0U) == osOK;

            /* 消费两轴最新反馈帧，邮箱为空时传 NULL 由模块检查旧帧时效 */
            MOTOR_RM_Feedback_t yaw_feedback;
            MOTOR_RM_Feedback_t pitch_feedback;
            const bool yaw_received = MotorGimbal_ReadFeedback(task_runtime.msgq.gimbal_yaw_feedback, &yaw_feedback);
            const bool pitch_received = MotorGimbal_ReadFeedback(
                task_runtime.msgq.gimbal_pitch_feedback, &pitch_feedback);
            Gimbal_UpdateFeedback(&gimbal, yaw_received ? &yaw_feedback : NULL,
                                  pitch_received ? &pitch_feedback : NULL, imu_received ? &imu : NULL, BSP_TIME_Get());

            /* 底盘在线与小陀螺共用同一状态快照，空邮箱保留上次状态，读取错误按离线确认 */
            Gimbal_ChassisState_t received_state;
            const osStatus_t chassis_status = osMessageQueueGet(task_runtime.msgq.chassis_gimbal, &received_state,
                                                                NULL, 0U);
            if (chassis_status == osOK)
            {
                chassis_state_cache = received_state;
            }
            else if (chassis_status != osErrorResource)
            {
                chassis_state_cache = GIMBAL_CHASSIS_OFFLINE;
            }

            /* 每周期固定命令来源，遥控来源检查在线许可，手动来源沿用独立调试路径 */
            const bool debug_enabled = gimbal_debug_enabled;
            if (!debug_enabled)
            {
                /* 接收最新遥控帧并保留源时间，读取失败时撤销缓存 */
                DR16_State_t received;
                const osStatus_t status = osMessageQueueGet(task_runtime.msgq.dr16_gimbal_state, &received, NULL, 0U);
                if (status == osOK)
                {
                    remote_cache = received;
                    remote_cache_valid = true;
                }
                else if (status != osErrorResource)
                {
                    remote_cache_valid = false;
                }

                /* 根据遥控快照和环路开关生成本周期命令 */
                const uint64_t now_us = BSP_TIME_Get();
                Gimbal_Command_t parsed_command;
                remote_cache_valid = Cmd_ParseGimbal(&remote_command, &remote_cache, remote_cache_valid,
                    now_us, period_s, Gimbal_HasLatchedFault(&gimbal), &parsed_command);
                const bool speed_enabled = gimbal_remote_speed_loop_enabled;
                const bool angle_enabled = gimbal_remote_angle_loop_enabled;
                Cmd_SelectGimbalLoops(&parsed_command, speed_enabled, angle_enabled);
                gimbal_command = parsed_command;
            }
#if MOTOR_GIMBAL_ENABLE_SINE_TEST
            /* 由云台模块生成遥控测试轨迹，手动调试时重置轨迹状态 */
            Cmd_UpdateGimbalSineTest(&gimbal, &gimbal_command, period_s, debug_enabled,
                                     gimbal_sine_test_enabled, gimbal_sine_feedforward_enabled);
#endif
#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
            /* 扫频在命令快照前接管 gimbal_command，保护触发时本周期即切到 RELAX */
            MotorGimbal_UpdateSweep(debug_enabled, period_s);
#endif
            /* 从调试可写命令读取本周期快照，模块统一校验并执行闭环与保护后导出电流 */
            const Gimbal_Command_t command = *(const volatile Gimbal_Command_t *)&gimbal_command;
            Gimbal_Control(&gimbal, &command, chassis_state_cache, period_s);
            Gimbal_DumpOutput(&gimbal, &output);
#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
            /* 扰动叠加在输出闸门之后，只作用于运行中的 yaw，并按 yaw 限流再次限幅 */
            MotorGimbal_ApplyDisturbance(debug_enabled, &output);
            /* 每周期记录 yaw 角度、速度与实际输出电流，供离线辨识使用 */
            Gimbal_DebugLog_Push(gimbal.yaw.target_angle_deg, gimbal.yaw.angle_deg, gimbal.yaw.target_speed_rad_s,
                                 gimbal.yaw.speed_rad_s, output.yaw_current_a);
#endif
        }

        /* 发布失败时 CAN 任务按空邮箱输出零电流，同步让两轴停机，避免积分在零输出期间累计 */
        if (!MotorGimbal_PublishOutput(&output) && initialized)
        {
#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
            /* 输出链路异常时终止扫频，避免下一周期重新接管命令 */
            if (gimbal_sweep_status == GIMBAL_SWEEP_RUNNING)
            {
                MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_OUTPUT_FAILED);
            }
#endif
            Gimbal_Command_t relax_command =
            {
                .mode = GIMBAL_MODE_RELAX,
            };
            Gimbal_Control(&gimbal, &relax_command, chassis_state_cache, period_s);
            Cmd_ResetGimbal(&remote_command);
            gimbal_command.mode = GIMBAL_MODE_RELAX;
            gimbal_command.yaw.rate_rad_s = 0.0f;
            gimbal_command.pitch.rate_rad_s = 0.0f;
        }

        /* 正常运行使用绝对节拍，错过周期时跳过补算，避免追赶产生连续重复输出 */
        if ((uint32_t)(now_tick - tick) >= delay_tick)
        {
            tick = now_tick;
        }
        tick += delay_tick;
        osDelayUntil(tick);
    }
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 从容量为 1 的反馈邮箱取得一帧新反馈
 *
 * @param queue 元素为 MOTOR_RM_Feedback_t 的反馈邮箱
 * @param feedback 新反馈帧
 * @return bool 取得新帧时返回 true，邮箱为空或读取失败时返回 false
 */
static bool MotorGimbal_ReadFeedback(osMessageQueueId_t queue, MOTOR_RM_Feedback_t *feedback)
{
    return osMessageQueueGet(queue, feedback, NULL, 0U) == osOK;
}

/**
 * @brief 向容量为 1 的云台输出邮箱发布最新电流
 *
 * @param output 本周期两轴输出电流
 * @return bool 邮箱重置并写入成功时返回 true，否则返回 false
 */
static bool MotorGimbal_PublishOutput(const Gimbal_Output_t *output)
{
    osMessageQueueId_t queue = task_runtime.msgq.gimbal_output;
    return osMessageQueueReset(queue) == osOK && osMessageQueuePut(queue, output, 0U, 0U) == osOK;
}

#if MOTOR_GIMBAL_ENABLE_DEBUG_LOG
/**
 * @brief 校验扫频参数，任一项非有限或越界即判为非法
 *
 * @param config 待校验的扫频参数
 * @param max_speed_rad_s yaw 速度目标上限，单位：rad/s，幅值不得超过该值
 * @return bool 参数合法时返回 true
 */
static bool MotorGimbal_SweepConfigValid(const Gimbal_SweepConfig_t *config, float max_speed_rad_s)
{
    const bool amplitude_valid = isfinite(config->amplitude_rad_s) && config->amplitude_rad_s > 0.0f &&
                                 config->amplitude_rad_s <= MOTOR_GIMBAL_SWEEP_MAX_AMPLITUDE_RAD_S &&
                                 config->amplitude_rad_s <= max_speed_rad_s;
    const bool frequency_valid = isfinite(config->start_hz) && config->start_hz > 0.0f &&
                                 isfinite(config->end_hz) && config->end_hz > config->start_hz &&
                                 config->end_hz <= (float)MOTOR_GIMBAL_FREQ * 0.25f;
    const bool time_valid = isfinite(config->duration_s) && config->duration_s > 0.0f &&
                            config->duration_s <= MOTOR_GIMBAL_SWEEP_MAX_DURATION_S &&
                            isfinite(config->fade_s) && config->fade_s >= 0.0f &&
                            2.0f * config->fade_s < config->duration_s;
    const bool limit_valid = isfinite(config->angle_limit_deg) && config->angle_limit_deg > 0.0f &&
                             config->angle_limit_deg <= MOTOR_GIMBAL_SWEEP_MAX_ANGLE_LIMIT_DEG;
    return amplitude_valid && frequency_valid && time_valid && limit_valid;
}

/**
 * @brief 计算对数扫频在指定时刻的速度激励
 *
 * 瞬时频率 f(t) = f0·k^(t/T)，k = f1/f0；相位按解析式计算，避免逐周期累加误差
 * 激励取余弦并乘升余弦淡入淡出窗，起止速度均为零
 *
 * @param time_s 激励段已运行时长，单位：s
 * @return float yaw 速度目标，单位：rad/s
 */
static float MotorGimbal_SweepRate(float time_s)
{
    const Gimbal_SweepConfig_t *config = &sweep_active;
    const float duration_s = config->duration_s;
    const float phase_rad = 2.0f * MOTOR_GIMBAL_PI * config->start_hz * duration_s / sweep_log_ratio *
                            (expf(sweep_log_ratio * time_s / duration_s) - 1.0f);

    float window = 1.0f;
    if (config->fade_s > 0.0f)
    {
        if (time_s < config->fade_s)
        {
            window = 0.5f * (1.0f - cosf(MOTOR_GIMBAL_PI * time_s / config->fade_s));
        }
        else if (time_s > duration_s - config->fade_s)
        {
            const float remain_s = fmaxf(duration_s - time_s, 0.0f);
            window = 0.5f * (1.0f - cosf(MOTOR_GIMBAL_PI * remain_s / config->fade_s));
        }
    }
    return config->amplitude_rad_s * window * cosf(phase_rad);
}

/**
 * @brief 写入扫频接管的两轴命令，pitch 速度目标固定为零
 *
 * @param mode 两轴共用模式
 * @param yaw_rate_rad_s yaw 速度目标，单位：rad/s
 * @return 无返回值
 */
static void MotorGimbal_WriteSweepCommand(Gimbal_Mode_t mode, float yaw_rate_rad_s)
{
    gimbal_command.mode = mode;
    gimbal_command.yaw.source = GIMBAL_TARGET_INCREMENT;
    gimbal_command.yaw.rate_rad_s = yaw_rate_rad_s;
    gimbal_command.pitch.source = GIMBAL_TARGET_INCREMENT;
    gimbal_command.pitch.rate_rad_s = 0.0f;
}

/**
 * @brief 结束正在运行的扫频并让两轴本周期切到 RELAX
 *
 * @param status 结束后的运行状态
 * @param reason 结束原因
 * @return 无返回值
 */
static void MotorGimbal_StopSweep(Gimbal_SweepStatus_t status, Gimbal_SweepStopReason_t reason)
{
    gimbal_sweep_stop_reason = reason;
    gimbal_sweep_status = status;
    gimbal_sweep_start = false;
    sweep_armed = false;
    MotorGimbal_WriteSweepCommand(GIMBAL_MODE_RELAX, 0.0f);
}

/**
 * @brief 拒绝启动扫频，不改动当前命令
 *
 * @param reason 拒绝原因
 * @return 无返回值
 */
static void MotorGimbal_RejectSweep(Gimbal_SweepStopReason_t reason)
{
    gimbal_sweep_stop_reason = reason;
    gimbal_sweep_status = GIMBAL_SWEEP_ABORTED;
    gimbal_sweep_start = false;
}

/**
 * @brief 推进扫频状态机并在运行时接管 gimbal_command
 *
 * 启动后先以零速度目标切到 SPEED，等待 yaw 进入运行再锁存起点、清空日志并开始激励
 * 每周期依次检查调试模式、手动终止、角度有效、运行状态、偏离限值与完成时间
 *
 * @param debug_enabled 本周期是否处于调试模式
 * @param period_s 本周期实际控制周期，单位：s
 * @return 无返回值
 */
static void MotorGimbal_UpdateSweep(bool debug_enabled, float period_s)
{
    if (gimbal_sweep_status != GIMBAL_SWEEP_RUNNING)
    {
        if (!gimbal_sweep_start)
        {
            return;
        }
        if (!debug_enabled)
        {
            MotorGimbal_RejectSweep(GIMBAL_SWEEP_STOP_NOT_DEBUG);
            return;
        }
        const Gimbal_SweepConfig_t config = *(const volatile Gimbal_SweepConfig_t *)&gimbal_sweep_config;
        if (!MotorGimbal_SweepConfigValid(&config, gimbal.config.yaw.max_speed_rad_s))
        {
            MotorGimbal_RejectSweep(GIMBAL_SWEEP_STOP_INVALID_CONFIG);
            return;
        }
        sweep_active = config;
        sweep_log_ratio = logf(config.end_hz / config.start_hz);
        sweep_time_s = 0.0f;
        sweep_arm_time_s = 0.0f;
        sweep_armed = false;
        gimbal_sweep_elapsed_s = 0.0f;
        gimbal_sweep_stop_reason = GIMBAL_SWEEP_STOP_NONE;
        gimbal_sweep_status = GIMBAL_SWEEP_RUNNING;
    }

    if (!debug_enabled)
    {
        /* 本周期遥控命令已生成，强制 RELAX 一个周期并重置遥控上下文，下一周期由遥控重新起控 */
        Cmd_ResetGimbal(&remote_command);
        MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_DEBUG_EXIT);
        return;
    }
    if (!gimbal_sweep_start)
    {
        MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_USER);
        return;
    }

    const float angle_deg = gimbal.yaw.angle_deg;
    const bool yaw_running = gimbal.yaw.state == GIMBAL_AXIS_RUNNING;
    const float dt_s = (isfinite(period_s) && period_s > 0.0f) ? period_s : 0.0f;

    if (!sweep_armed)
    {
        if (!(yaw_running && isfinite(angle_deg)))
        {
            /* 等待 yaw 从 RELAX 进入运行，超时视为无法起控 */
            sweep_arm_time_s += dt_s;
            if (sweep_arm_time_s > MOTOR_GIMBAL_SWEEP_ARM_TIMEOUT_S)
            {
                MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_AXIS_NOT_RUNNING);
                return;
            }
            MotorGimbal_WriteSweepCommand(GIMBAL_MODE_SPEED, 0.0f);
            return;
        }
        sweep_armed = true;
        gimbal_sweep_start_angle_deg = angle_deg;
        Gimbal_DebugLog_Start();
    }

    if (!isfinite(angle_deg))
    {
        MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_ANGLE_INVALID);
        return;
    }
    if (!yaw_running)
    {
        MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_AXIS_NOT_RUNNING);
        return;
    }
    if (fabsf(angle_deg - gimbal_sweep_start_angle_deg) > sweep_active.angle_limit_deg)
    {
        MotorGimbal_StopSweep(GIMBAL_SWEEP_ABORTED, GIMBAL_SWEEP_STOP_ANGLE_LIMIT);
        return;
    }
    if (sweep_time_s >= sweep_active.duration_s)
    {
        MotorGimbal_StopSweep(GIMBAL_SWEEP_DONE, GIMBAL_SWEEP_STOP_COMPLETED);
        return;
    }

    MotorGimbal_WriteSweepCommand(GIMBAL_MODE_SPEED, MotorGimbal_SweepRate(sweep_time_s));
    sweep_time_s += dt_s;
    gimbal_sweep_elapsed_s = sweep_time_s;
}

/**
 * @brief 在 yaw 输出上叠加调试扰动电流
 *
 * 非调试模式或扰动非有限时清零扰动变量；yaw 未运行时不叠加，保持输出闸门的零电流
 *
 * @param debug_enabled 本周期是否处于调试模式
 * @param output 本周期两轴输出，原地修改 yaw 电流
 * @return 无返回值
 */
static void MotorGimbal_ApplyDisturbance(bool debug_enabled, Gimbal_Output_t *output)
{
    const float disturbance_a = gimbal_yaw_disturbance_current_a;
    if (!debug_enabled || !isfinite(disturbance_a))
    {
        gimbal_yaw_disturbance_current_a = 0.0f;
        return;
    }
    if (gimbal.yaw.state != GIMBAL_AXIS_RUNNING)
    {
        return;
    }
    const float limit_a = gimbal.config.yaw.max_current_a;
    if (!(isfinite(limit_a) && limit_a > 0.0f))
    {
        return;
    }
    const float clipped_a = fmaxf(-MOTOR_GIMBAL_DISTURBANCE_MAX_A, fminf(disturbance_a, MOTOR_GIMBAL_DISTURBANCE_MAX_A));
    const float current_a = output->yaw_current_a + clipped_a;
    output->yaw_current_a = fmaxf(-limit_a, fminf(current_a, limit_a));
}
#endif
