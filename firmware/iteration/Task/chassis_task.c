/*
  程序说明: 每 20 ms 更新底盘闭环和四轮输出；初始化由主任务统一调用。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-23
*/

#include "chassis_task.h"

#include <string.h>
#include <math.h>

#include "cmsis_os.h"

#include "X_V2.h"
#include "zdt_can.h"
#include "ops9.h"
#include "hw101.h"

/*
 * 底盘主循环采用 20 ms 周期：读取控制器输出、生成四轮 F6 指令，
 * 再通过一条多电机命令发送。X/Y 位置来源由宏选择，航向均用 HW101。
 */
#define CHASSIS_TASK_PERIOD_MS             (20U)
#define CHASSIS_STARTUP_DELAY_MS          (100U)
#define CHASSIS_HEARTBEAT_TIMEOUT_MS      (300U)
#define CHASSIS_MOTOR_POSITION_PERIOD_MS  (20U) /* 电机模式中 ID5～8 的 0x36 反馈周期。 */

volatile ChassisControlState_t chassis_debug_state;
static ChassisControlConfig_t task_config;
static volatile ChassisTaskStartupState_t chassis_startup_state =
    CHASSIS_TASK_STARTING;
/* Keil Watch：用于判断 CAN 发送或任务调度是否把 20 ms 控制周期拉长。 */
volatile uint32_t chassis_debug_cycle_ms;
volatile uint32_t chassis_debug_cycle_max_ms;
volatile uint32_t chassis_debug_cycle_overrun_count;
volatile uint32_t chassis_debug_send_ms;
volatile uint32_t chassis_debug_send_max_ms;

volatile OpsHeadingDebug_t ops_heading_debug = {
#if (CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_MOTOR) || \
    (OPS_HEADING_CORRECTION_ENABLE == 0U)
    .enabled = 0U
#else
    .enabled = OPS_HEADING_CORRECTION_ENABLE
#endif
};
static volatile uint8_t ops_heading_realign_requested;

/* 周期校正私有状态；全部由底盘任务访问，外部仅通过请求标志重新对齐。 */
#if (CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_OPS9) && \
    (OPS_HEADING_CORRECTION_ENABLE != 0U)
static struct
{
    uint8_t pair_valid;
    uint32_t ops_frame;
    uint32_t hw_frame;
    uint32_t hw_time_ms;
    uint32_t period_start_ms;
    float previous_hw_yaw;
} heading_sync;
#endif

#if (CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_OPS9) && \
    (OPS_HEADING_CORRECTION_ENABLE != 0U)
/* 相减后再归一化，正确处理 +179/-179 度边界；只接受已经检查过的有限角度。 */
static float ChassisTask_WrapHeading(float angle)
{
    angle = fmodf(angle + 180.0f, 360.0f);
    if (angle < 0.0f) angle += 360.0f;
    return angle - 180.0f;
}
#endif

void ChassisTask_RequestOpsHeadingRealign(void)
{
    ops_heading_realign_requested = 1U;
}

#if (CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_OPS9) && \
    (OPS_HEADING_CORRECTION_ENABLE != 0U)
/* 上电第一组同步新帧建立一次固定对应关系；之后只按 HW101 的角度变化校正。 */
static void ChassisTask_CaptureHeadingReference(const OPS9_Data_t *ops,
                                               const HW101_Data_t *hw,
                                               uint32_t now_ms)
{
    ops_heading_debug.ops_reference_deg = ops->heading_deg;
    ops_heading_debug.hw_reference_deg = hw->yaw_deg;
    ops_heading_debug.reference_valid = 1U;
    ops_heading_debug.yaw_sign = OPS_HEADING_FIXED_SIGN;
    ops_heading_debug.phase = OPS_HEADING_READY;
    ops_heading_debug.reason = OPS_HEADING_REASON_WAIT_PERIOD;
    heading_sync.period_start_ms = now_ms - OPS_HEADING_CORRECTION_PERIOD_MS;
}

/*
 * 底盘任务每 20 ms 检查一次，成功发送 ACTJ 后至少间隔 100 ms 再发。
 * 原始 OPS 坐标系的目标 = OPS 初始角 + 固定方向符号 × (HW 当前角 - HW 初始角)。
 * 不发送 ACT0/ACTX/ACTY，不重置 XY；校正后的数据仍经过原底盘跳变/故障检查。
 */
static void ChassisTask_UpdateOpsHeading(uint32_t now_ms, const ChassisControlState_t *state)
{
    OPS9_Data_t ops;
    HW101_Data_t hw;
    int32_t skew_ms;
    uint32_t sample_ms;
    float step;
    HAL_StatusTypeDef status;

    if (ops_heading_realign_requested != 0U)
    {
        ops_heading_realign_requested = 0U;
        memset(&heading_sync, 0, sizeof(heading_sync));
        ops_heading_debug.reference_valid = 0U;
        ops_heading_debug.yaw_sign = 0;
        ops_heading_debug.direction_votes = 0U;
        ops_heading_debug.phase = OPS_HEADING_WAIT_REFERENCE;
    }
    if (ops_heading_debug.enabled == 0U)
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_DISABLED;
        return;
    }
    /* 兼容旧暂停状态：保留原始角度参考，恢复渐进校正。 */
    if (ops_heading_debug.phase == OPS_HEADING_SUSPENDED)
        ops_heading_debug.phase = ops_heading_debug.reference_valid ?
            OPS_HEADING_READY : OPS_HEADING_WAIT_REFERENCE;
    if (state->mode == CHASSIS_CONTROL_FAULT || state->mode == CHASSIS_CONTROL_SENSOR_HOLD ||
        state->sensor_fault != 0U || state->recovery_active != 0U)
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_CONTROL_HOLD;
        heading_sync.pair_valid = 0U;
        return;
    }
    if (!OPS9_GetLatest(&ops) || !HW101_GetData(&hw) ||
        (uint32_t)(now_ms - ops.last_update_ms) > OPS_HEADING_FRESH_MS ||
        (uint32_t)(now_ms - hw.last_update_ms) > OPS_HEADING_FRESH_MS ||
        !isfinite(ops.heading_deg) || !isfinite(ops.x_mm) || !isfinite(ops.y_mm) ||
        !isfinite(hw.yaw_deg))
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_SENSOR_STALE;
        heading_sync.pair_valid = 0U;
        return;
    }
    skew_ms = (int32_t)(ops.last_update_ms - hw.last_update_ms);
    if (skew_ms > (int32_t)OPS_HEADING_PAIR_SKEW_MS ||
        skew_ms < -(int32_t)OPS_HEADING_PAIR_SKEW_MS ||
        (heading_sync.pair_valid != 0U &&
         (ops.frame_count == heading_sync.ops_frame || hw.frame_count == heading_sync.hw_frame)))
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_WAIT_PAIR;
        return;
    }
    sample_ms = hw.last_update_ms - heading_sync.hw_time_ms;
    if (heading_sync.pair_valid == 0U || sample_ms == 0U || sample_ms > 2U * OPS_HEADING_FRESH_MS)
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_WAIT_PAIR;
        heading_sync.pair_valid = 1U;
        /* 必须先获得两个不同时间的新 HW 样本，才计算实际角速度。 */
        heading_sync.hw_time_ms = hw.last_update_ms;
        heading_sync.previous_hw_yaw = hw.yaw_deg;
        heading_sync.ops_frame = ops.frame_count;
        heading_sync.hw_frame = hw.frame_count;
        return;
    }
    ops_heading_debug.hw_rate_dps = ChassisTask_WrapHeading(hw.yaw_deg - heading_sync.previous_hw_yaw) * 1000.0f / (float)sample_ms;
    heading_sync.hw_time_ms = hw.last_update_ms;
    heading_sync.previous_hw_yaw = hw.yaw_deg;
    heading_sync.ops_frame = ops.frame_count;
    heading_sync.hw_frame = hw.frame_count;

    if (ops_heading_debug.phase == OPS_HEADING_WAIT_REFERENCE)
    {
        ChassisTask_CaptureHeadingReference(&ops, &hw, now_ms);
        return;
    }
    ops_heading_debug.target_heading_deg = ChassisTask_WrapHeading(
        ops_heading_debug.ops_reference_deg + (float)ops_heading_debug.yaw_sign *
        ChassisTask_WrapHeading(hw.yaw_deg - ops_heading_debug.hw_reference_deg));
    step = ChassisTask_WrapHeading(ops_heading_debug.target_heading_deg - ops.heading_deg);
    ops_heading_debug.heading_error_deg = step;
    /* 不因角度偏差大小停用；持续跟随 HW101 换算后的完整目标。 */
    if ((uint32_t)(now_ms - heading_sync.period_start_ms) < OPS_HEADING_CORRECTION_PERIOD_MS)
    {
        ops_heading_debug.reason = OPS_HEADING_REASON_WAIT_PERIOD;
        return;
    }
    /* HW101 为航向基准：一次写入完整目标，不限制偏差修正幅度。
     * 保留启动零点映射，不能直接用 HW 原始数值覆盖 OPS 坐标系。 */
    step = ops_heading_debug.target_heading_deg;
    status = OPS9_UpdateHeading(step);
    ops_heading_debug.last_tx_status = status;
    if (status == HAL_OK)
    {
        ops_heading_debug.sent_heading_deg = step;
        ops_heading_debug.last_send_ms = HAL_GetTick();
        heading_sync.period_start_ms = ops_heading_debug.last_send_ms;
        ++ops_heading_debug.tx_count;
        ops_heading_debug.reason = OPS_HEADING_REASON_NONE;
    }
    else if (status == HAL_BUSY)
    {
        ++ops_heading_debug.busy_count;
        ops_heading_debug.reason = OPS_HEADING_REASON_TX_BUSY;
    }
    else
    {
        ++ops_heading_debug.tx_error_count;
        ops_heading_debug.reason = OPS_HEADING_REASON_TX_ERROR;
        /* 硬件错误不以 20 ms 重复发送；到下一周期再试，避免拖慢底盘任务。 */
        heading_sync.period_start_ms = now_ms;
    }
}
#else
static void ChassisTask_UpdateOpsHeading(uint32_t now_ms,
                                         const ChassisControlState_t *state)
{
    /* OPS9 航向功能已从本固件编译路径排除，不读取角度或发送 ACTJ。 */
    (void)now_ms;
    (void)state;
    ops_heading_realign_requested = 0U;
    ops_heading_debug.enabled = 0U;
    ops_heading_debug.reason = OPS_HEADING_REASON_DISABLED;
}
#endif

/*
  函数说明: 清除四个底盘电机的旧状态，配置回传、使能与心跳。
  调用示例: ChassisTask_ConfigureDrivers(config);
  参数意义: config 为对应模块的配置结构。
*/
static HAL_StatusTypeDef ChassisTask_ConfigureDrivers(
    const ChassisControlConfig_t *config)
{
    static const uint8_t feedback_codes[4] = {
        X_V2_INFO_REALTIME_SPEED,
        X_V2_INFO_REALTIME_POSITION,
        X_V2_INFO_POSITION_ERROR,
        X_V2_INFO_STATUS
    };
    uint8_t index;
    uint8_t info_index;

    if (config == NULL)
    {
        return HAL_ERROR;
    }

    /* 清除驱动器堵转保护状态，避免上一次故障影响本次启动。 */
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        if (X_V2_Reset_Clog_Pro(config->motor_addr[index]) != HAL_OK)
        {
            return HAL_ERROR;
        }
        osDelay(5U);
    }

    /* 使能四个底盘电机，但不使用同步缓存启动。 */
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        if (X_V2_En_Control(config->motor_addr[index],
                            true,
                            false) != HAL_OK)
        {
            return HAL_ERROR;
        }
        osDelay(5U);
    }

    /* 速度模式持续运行时启用心跳保护，通信中断后由驱动器停机。 */
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        if (X_V2_Set_Heartbeat(config->motor_addr[index],
                               false,
                               CHASSIS_HEARTBEAT_TIMEOUT_MS) != HAL_OK)
        {
            return HAL_ERROR;
        }
        osDelay(2U);
    }

    /* 先清除驱动器遗留的定时回传；电机位移模式随后单独开启 0x36。 */
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        for (info_index = 0U; info_index < 4U; ++info_index)
        {
            if (X_V2_Timed_Return_Info(config->motor_addr[index],
                                       feedback_codes[info_index],
                                       0U) != HAL_OK)
            {
                return HAL_ERROR;
            }
            osDelay(2U);
        }
    }

#if CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_MOTOR
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        if (X_V2_Timed_Return_Info(config->motor_addr[index],
                                   X_V2_INFO_REALTIME_POSITION,
                                   CHASSIS_MOTOR_POSITION_PERIOD_MS) != HAL_OK)
            return HAL_ERROR;
        osDelay(2U);
    }
#endif

    return HAL_OK;
}

/*
  函数说明: 依次停止四个底盘电机，可选择同时失能。
  调用示例: ChassisTask_StopDrivers(config, disable);
  参数意义: config 为对应模块的配置结构。
            disable 为非零表示停止后同时失能。
*/
static void ChassisTask_StopDrivers(
    const ChassisControlConfig_t *config,
    uint8_t disable)
{
    uint8_t index;

    if (config == NULL)
    {
        return;
    }

    /* 先发送立即停止；初始化失败时再关闭驱动器使能。 */
    for (index = 0U; index < CHASSIS_MOTOR_COUNT; ++index)
    {
        (void)X_V2_Stop_Now(config->motor_addr[index], false);
        osDelay(2U);
        if (disable != 0U)
        {
            (void)X_V2_En_Control(config->motor_addr[index],
                                  false,
                                  false);
            osDelay(2U);
        }
    }
}

/*
  函数说明: 将控制器四轮目标打包为一组速度命令并发送。
  调用示例: ChassisTask_SendVelocity(setpoint);
  参数意义: setpoint 为四轮带符号目标转速，RPM。
*/
static HAL_StatusTypeDef ChassisTask_SendVelocity(
    const ChassisWheelSetpoint_t *setpoint)
{
    X_V2_Vel_Command_t commands[CHASSIS_MOTOR_COUNT];

    if (setpoint == NULL)
    {
        return HAL_ERROR;
    }

    /* 一个多电机 F6 命令中包含四条子命令，保证同一控制周期下发。 */
    ChassisControl_BuildMotorCommands(setpoint, commands);
    return X_V2_MultiMotor_Vel_Control(
        commands,
        CHASSIS_MOTOR_COUNT);
}

/*
  函数说明: 读取底盘驱动器初始化状态，供主任务决定是否接受动作。
  调用示例: ChassisTask_GetStartupState();
  参数意义: 无。
*/
ChassisTaskStartupState_t ChassisTask_GetStartupState(void)
{
    return chassis_startup_state;
}

/*
  函数说明: 等待主任务初始化完成后，每 20 ms 执行底盘闭环和四轮发令。
  调用示例: 由 CubeMX 创建的 StartChassisTask 调用 ChassisTask_Run(argument);
  参数意义: argument 为任务或定时器参数，当前未使用。
*/
void ChassisTask_Run(void *argument)
{
    ChassisControlConfig_t config;
    ChassisWheelSetpoint_t setpoint;
    ChassisControlState_t state;
    uint32_t next_wake;
    uint32_t previous_cycle_ms = 0U;
    uint32_t cycle_now_ms;
    uint32_t send_start_ms;
    uint8_t fault_handled;
    uint8_t update_ok;
    uint32_t receive_retry_ms = 0U;

    (void)argument;
    while (chassis_startup_state != CHASSIS_TASK_READY) osDelay(20U);
    config = task_config;
    fault_handled = 0U;
    next_wake = osKernelGetTickCount();

    for (;;)
    {
        cycle_now_ms = HAL_GetTick();
        if ((uint32_t)(cycle_now_ms - receive_retry_ms) >= 500U)
        {
            HW101_Data_t hw;
#if CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_OPS9
            OPS9_Data_t ops;
            (void)OPS9_GetLatest(&ops);
            if (!ops.valid || (uint32_t)(cycle_now_ms - ops.last_update_ms) > 500U)
                (void)OPS9_StartReceive();
#endif
            (void)HW101_GetData(&hw);
            if (!hw.valid || (uint32_t)(cycle_now_ms - hw.last_update_ms) > 500U)
                (void)HW101_StartReceive();
            receive_retry_ms = cycle_now_ms;
        }
        if (previous_cycle_ms != 0U)
        {
            chassis_debug_cycle_ms = cycle_now_ms - previous_cycle_ms;
            if (chassis_debug_cycle_ms > chassis_debug_cycle_max_ms)
            {
                chassis_debug_cycle_max_ms = chassis_debug_cycle_ms;
            }
            if (chassis_debug_cycle_ms > CHASSIS_TASK_PERIOD_MS)
            {
                ++chassis_debug_cycle_overrun_count;
            }
        }
        previous_cycle_ms = cycle_now_ms;

        /* 控制器返回 0 时通常表示故障，立即发送停止指令。 */
        update_ok = ChassisControl_Update(
            (float)CHASSIS_TASK_PERIOD_MS * 0.001f, &setpoint);
        /* 无论本次更新是否成功，状态快照和故障停车统一在这里处理。 */
        ChassisControl_GetState(&state);
        chassis_debug_state = state;
        if (state.mode == CHASSIS_CONTROL_FAULT)
        {
            if (fault_handled == 0U)
            {
                (void)ChassisTask_StopDrivers(&config, 0U);
                fault_handled = 1U;
            }
        }
        else if (update_ok != 0U)
        {
            fault_handled = 0U;
            send_start_ms = HAL_GetTick();
            if (ChassisTask_SendVelocity(&setpoint) != HAL_OK)
            {
                ChassisControl_FaultStopWithReason(CHASSIS_FAULT_CAN_TX);
                (void)ChassisTask_StopDrivers(&config, 0U);
                fault_handled = 1U;
            }
            chassis_debug_send_ms = HAL_GetTick() - send_start_ms;
            if (chassis_debug_send_ms > chassis_debug_send_max_ms)
            {
                chassis_debug_send_max_ms = chassis_debug_send_ms;
            }
        }

        /* 先完成底盘控制与 CAN 输出；故障停车时不再发送 OPS 校正。 */
        if (fault_handled != 0U && state.mode != CHASSIS_CONTROL_FAULT)
            ChassisControl_GetState(&state); /* CAN 发令失败后，使用刚设置的故障状态。 */
        ChassisTask_UpdateOpsHeading(HAL_GetTick(), &state);

        /* 使用绝对唤醒时间，避免单次 CAN 发送耗时造成周期漂移。 */
        next_wake += CHASSIS_TASK_PERIOD_MS;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + CHASSIS_TASK_PERIOD_MS;
        osDelayUntil(next_wake);
    }
}


/*
  函数说明: 初始化底盘控制器、HW101、所选位置反馈及四个电机；由 main_task 调用。
  调用示例: ChassisTask_Init();
  参数意义: 无。
*/
uint8_t ChassisTask_Init(void)
{
    if (chassis_startup_state == CHASSIS_TASK_READY) return 1U;
    ChassisControl_LoadDefaultConfig(&task_config);
    ChassisControl_Init(&task_config);
#if CHASSIS_POSITION_FEEDBACK_MODE == CHASSIS_POSITION_FEEDBACK_OPS9
    (void)OPS9_StartReceive();
#endif
    (void)HW101_StartReceive();
    osDelay(CHASSIS_STARTUP_DELAY_MS);
    if (ChassisTask_ConfigureDrivers(&task_config) != HAL_OK)
    {
        ChassisControl_FaultStopWithReason(CHASSIS_FAULT_INITIALIZATION);
        ChassisTask_StopDrivers(&task_config, 1U);
        chassis_startup_state = CHASSIS_TASK_FAULT;
        return 0U;
    }
    chassis_startup_state = CHASSIS_TASK_READY;
    return 1U;
}
