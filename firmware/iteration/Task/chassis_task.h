/*
  程序说明: 每 20 ms 更新底盘闭环和四轮输出；初始化由主任务统一调用。 本文件声明接口与数据类型。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-23
*/

#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

/* 底盘主任务：周期执行控制器，并发送四电机 F6 速度命令。 */

#ifdef __cplusplus
extern "C" {
#endif

#include "chassis_control.h"

/*
 * 底盘 X/Y 使用 OPS9、真实航向使用 HW101。ACTJ 只校正 OPS9 自身的航向。
 * 上电收到两路同步新帧后建立固定初始对应关系，不等待首次转动。
 */
#define OPS_HEADING_CORRECTION_ENABLE       (1U)
#define OPS_HEADING_FIXED_SIGN              (1) /* HW101 已在驱动取反；与 OPS9 的变化同号。 */
#if (OPS_HEADING_FIXED_SIGN != 1) && (OPS_HEADING_FIXED_SIGN != -1)
#error "OPS_HEADING_FIXED_SIGN must be +1 or -1"
#endif
#define OPS_HEADING_CORRECTION_PERIOD_MS (500U)
#define OPS_HEADING_FRESH_MS              (100U)
#define OPS_HEADING_PAIR_SKEW_MS           (20U)
#define OPS_HEADING_MAX_STEP_DEG          (1.0f) /* 旧版兼容常量；全量校正不再使用。 */
#define OPS_HEADING_MAX_ERROR_DEG         (5.0f) /* 旧版兼容常量，不再作为停用门限。 */

typedef enum
{
    OPS_HEADING_WAIT_REFERENCE = 0U,
    OPS_HEADING_WAIT_DIRECTION,
    OPS_HEADING_READY,
    OPS_HEADING_SUSPENDED /* 保留旧枚举数值；检测到该状态后自动恢复。 */
} OpsHeadingPhase_t;

typedef enum
{
    OPS_HEADING_REASON_NONE = 0U,
    OPS_HEADING_REASON_DISABLED,
    OPS_HEADING_REASON_CONTROL_HOLD,
    OPS_HEADING_REASON_SENSOR_STALE,
    OPS_HEADING_REASON_WAIT_PAIR,
    OPS_HEADING_REASON_WAIT_STILL,
    OPS_HEADING_REASON_WAIT_DIRECTION,
    OPS_HEADING_REASON_HIGH_RATE,
    OPS_HEADING_REASON_WAIT_PERIOD,
    OPS_HEADING_REASON_TX_BUSY,
    OPS_HEADING_REASON_TX_ERROR,
    OPS_HEADING_REASON_LARGE_ERROR
} OpsHeadingReason_t;

typedef struct
{
    uint8_t enabled;                 /* Watch 写 0 可临时关闭校正。 */
    uint8_t reference_valid;
    int8_t yaw_sign;                 /* 0：未确认；+1：同向；-1：反向。 */
    uint8_t direction_votes;
    OpsHeadingPhase_t phase;
    OpsHeadingReason_t reason;
    float ops_reference_deg;
    float hw_reference_deg;
    float target_heading_deg;       /* 按固定初始坐标换算的 OPS 目标角，不是 HW 原始 yaw。 */
    float heading_error_deg;
    float sent_heading_deg;         /* 上一帧已发送的 HW101 映射完整目标；不代表 OPS 已确认执行。 */
    float hw_rate_dps;
    uint32_t last_send_ms;
    uint32_t tx_count;
    uint32_t busy_count;
    uint32_t tx_error_count;
    HAL_StatusTypeDef last_tx_status;
} OpsHeadingDebug_t;

extern volatile OpsHeadingDebug_t ops_heading_debug;

/*
 * 请求重新采集 OPS9/HW101 当前角度对应关系，下一组同步新帧生效。
 * 不修改底盘控制原点、目标或故障。
 */
void ChassisTask_RequestOpsHeadingRealign(void);

/*
  函数说明: 初始化底盘控制器、OPS9/HW101 接收及四个电机；由 main_task 调用。
  调用示例: ChassisTask_Init();
  参数意义: 无。
*/
uint8_t ChassisTask_Init(void);

/*
  函数说明: 等待主任务初始化完成后，每 20 ms 执行底盘闭环和四轮发令。
  调用示例: 由 CubeMX 创建的 StartChassisTask 调用 ChassisTask_Run(argument);
  参数意义: argument 为任务或定时器参数，当前未使用。
*/
void ChassisTask_Run(void *argument);

/* 底盘驱动器配置完成后才为 READY；失败时保持 FAULT。 */
typedef enum
{
    CHASSIS_TASK_STARTING = 0U,
    CHASSIS_TASK_READY,
    CHASSIS_TASK_FAULT
} ChassisTaskStartupState_t;

/*
  函数说明: 读取底盘驱动器初始化状态，供主任务决定是否接受动作。
  调用示例: ChassisTask_GetStartupState();
  参数意义: 无。
*/
ChassisTaskStartupState_t ChassisTask_GetStartupState(void);

/* 便于 Keil Watch 观察底盘当前控制状态。 */
extern volatile ChassisControlState_t chassis_debug_state;

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_TASK_H */
