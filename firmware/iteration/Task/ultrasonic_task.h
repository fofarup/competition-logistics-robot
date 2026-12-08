/*
  程序说明: 每 50 ms 推进探头允许间隔内的测距，并提供结果快照。 本文件声明接口与数据类型。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-23
*/

#ifndef ULTRASONIC_TASK_H
#define ULTRASONIC_TASK_H
#include "hcsr04.h"
#define ULTRASONIC_TASK_PERIOD_MS (50U)
/* Keil Watch：0 前、1 左、2 后；distance_mm 仅在 status==HCSR04_VALID 时有效。
 * sequence 每完成一次测量加 1，timestamp_ms 是该次测量的毫秒时刻。 */
extern volatile HCSR04_Reading_t ultrasonic_debug_readings[HCSR04_CHANNEL_COUNT];
/*
  函数说明: 初始化测距驱动，由 main_task 在业务启动阶段调用。
  调用示例: UltrasonicTask_Init();
  参数意义: 无。
*/
uint8_t UltrasonicTask_Init(void);
/*
  函数说明: 每 50 ms 推进非阻塞测距，按探头允许间隔更新数据，不执行避障决策。
  调用示例: 由 CubeMX 创建的 StartUltrasonicTask 调用 UltrasonicTask_Run(argument);
  参数意义: argument 为任务或定时器参数，当前未使用。
*/
void UltrasonicTask_Run(void *argument);
/*
  函数说明: 查询超声波驱动是否已完成初始化。
  调用示例: UltrasonicTask_Ready();
  参数意义: 无。
*/
uint8_t UltrasonicTask_Ready(void);
/*
  函数说明: 在临界区复制指定探头最近的测距状态、时间戳和序号。
  调用示例: UltrasonicTask_GetReading(HCSR04_FRONT, &reading);
  参数意义: channel 为前方、左侧或后方探头枚举。
            reading 为测距结果、状态、采样时刻与序号。
*/
void UltrasonicTask_GetReading(HCSR04_Channel_t channel, HCSR04_Reading_t *reading);
/*
  函数说明: 切换前方探头优先模式，供 Route 行走时缩短前方检测间隔。
  调用示例: UltrasonicTask_SetFrontPriority(enabled);
  参数意义: enabled 为非零表示启用，零表示关闭。
*/
void UltrasonicTask_SetFrontPriority(uint8_t enabled);
/* 停车扫描时优先采集指定探头；关闭后恢复普通轮询。 */
void UltrasonicTask_SetFocus(HCSR04_Channel_t channel, uint8_t enabled);
/* 可选前探头后台优先；当前 Route 跑图使用 SetScanEnabled 控制停测。 */
void UltrasonicTask_SetFrontOnly(uint8_t enabled);
/* 跑图移动时禁止发起新测距；已发出的回波仍由任务收尾。 */
void UltrasonicTask_SetScanEnabled(uint8_t enabled);
/* 1 表示当前没有等待中的回波，移动前可确认扫描已停。 */
uint8_t UltrasonicTask_IsIdle(void);
/* V2 单探头扫描：只发指定次数的新脉冲，返回开始前的样本序号。 */
uint8_t UltrasonicTask_BeginRequest(HCSR04_Channel_t channel,
    uint8_t max_samples, uint32_t *baseline_sequence);
/* 取出本次 V2 请求的新样本；最多缓存 3 帧，避免主任务忙时跳过中间帧。 */
uint8_t UltrasonicTask_TakeRequestReading(HCSR04_Reading_t *reading);
void UltrasonicTask_CancelRequest(void);
uint8_t UltrasonicTask_ScanEnabled(void);
#endif
