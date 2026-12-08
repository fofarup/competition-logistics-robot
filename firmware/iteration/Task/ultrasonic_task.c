/*
  程序说明: 每 50 ms 推进探头允许间隔内的测距，并提供结果快照。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6 机械臂与麦克纳姆移动平台。
  日    期: 2026-10-23
*/

#include "ultrasonic_task.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>

static HCSR04_Reading_t latest[HCSR04_CHANNEL_COUNT] = {
    { HCSR04_NOT_READY, 0U, 0U, 0U },
    { HCSR04_NOT_READY, 0U, 0U, 0U },
    { HCSR04_NOT_READY, 0U, 0U, 0U }
};
/* 三路最近一次测量的全局快照，便于 Keil Watch 按通道查看。 */
volatile HCSR04_Reading_t ultrasonic_debug_readings[HCSR04_CHANNEL_COUNT] = {
    { HCSR04_NOT_READY, 0U, 0U, 0U },
    { HCSR04_NOT_READY, 0U, 0U, 0U },
    { HCSR04_NOT_READY, 0U, 0U, 0U }
};
static volatile uint8_t ready;
static volatile uint8_t front_priority;
static volatile uint8_t front_only;
static volatile uint8_t scan_enabled = 1U;
static volatile uint8_t measurement_active;
static volatile HCSR04_Channel_t focus_channel = HCSR04_CHANNEL_COUNT;
static volatile uint8_t request_remaining;
static HCSR04_Reading_t request_samples[3U];
static uint8_t request_read_index;
static uint8_t request_write_index;
static uint8_t request_count;

/*
  函数说明: 初始化测距驱动，由 main_task 在业务启动阶段调用。
  调用示例: UltrasonicTask_Init();
  参数意义: 无。
*/
uint8_t UltrasonicTask_Init(void)
{
    ready = HCSR04_Init();
    return ready;
}

/*
  函数说明: 查询超声波驱动是否已完成初始化。
  调用示例: UltrasonicTask_Ready();
  参数意义: 无。
*/
uint8_t UltrasonicTask_Ready(void)
{
    return ready;
}

/*
  函数说明: 切换前方探头优先模式，供 Route 行走时缩短前方检测间隔。
  调用示例: UltrasonicTask_SetFrontPriority(enabled);
  参数意义: enabled 为非零表示启用，零表示关闭。
*/
void UltrasonicTask_SetFrontPriority(uint8_t enabled)
{
    front_priority = enabled != 0U;
}

void UltrasonicTask_SetFocus(HCSR04_Channel_t channel, uint8_t enabled)
{
    /* 指定探头优先于普通轮询，供停车扫描当前候选方向。 */
    focus_channel = (enabled != 0U && channel < HCSR04_CHANNEL_COUNT) ?
                    channel : HCSR04_CHANNEL_COUNT;
}

void UltrasonicTask_SetFrontOnly(uint8_t enabled)
{
    front_only = enabled != 0U;
}

void UltrasonicTask_SetScanEnabled(uint8_t enabled)
{
    /* 与任务里的 HCSR04_Start 使用同一临界区，禁用返回后不会再发新脉冲。 */
    taskENTER_CRITICAL();
    scan_enabled = enabled != 0U;
    if (enabled == 0U) request_remaining = 0U;
    taskEXIT_CRITICAL();
}

uint8_t UltrasonicTask_BeginRequest(HCSR04_Channel_t channel,
    uint8_t max_samples, uint32_t *baseline_sequence)
{
    uint8_t accepted = 0U;
    if (baseline_sequence == NULL || channel >= HCSR04_CHANNEL_COUNT ||
        max_samples == 0U || max_samples > 3U || ready == 0U) return 0U;
    taskENTER_CRITICAL();
    if (measurement_active == 0U && scan_enabled == 0U)
    {
        *baseline_sequence = latest[channel].sequence;
        request_read_index = 0U;
        request_write_index = 0U;
        request_count = 0U;
        focus_channel = channel;
        request_remaining = max_samples;
        scan_enabled = 1U;
        accepted = 1U;
    }
    taskEXIT_CRITICAL();
    return accepted;
}

uint8_t UltrasonicTask_TakeRequestReading(HCSR04_Reading_t *reading)
{
    uint8_t available = 0U;
    if (reading == NULL) return 0U;
    taskENTER_CRITICAL();
    if (request_count != 0U)
    {
        *reading = request_samples[request_read_index];
        request_read_index = (uint8_t)((request_read_index + 1U) % 3U);
        --request_count;
        available = 1U;
    }
    taskEXIT_CRITICAL();
    return available;
}

void UltrasonicTask_CancelRequest(void)
{
    taskENTER_CRITICAL();
    scan_enabled = 0U;
    request_remaining = 0U;
    request_count = 0U;
    request_read_index = 0U;
    request_write_index = 0U;
    focus_channel = HCSR04_CHANNEL_COUNT;
    taskEXIT_CRITICAL();
}

uint8_t UltrasonicTask_ScanEnabled(void)
{
    return scan_enabled;
}

uint8_t UltrasonicTask_IsIdle(void)
{
    uint8_t idle;
    taskENTER_CRITICAL();
    idle = measurement_active == 0U;
    taskEXIT_CRITICAL();
    return idle;
}

/*
  函数说明: 在临界区复制指定探头最近的测距状态、时间戳和序号。
  调用示例: UltrasonicTask_GetReading(HCSR04_FRONT, &reading);
  参数意义: channel 为前方、左侧或后方探头枚举。
            reading 为测距结果、状态、采样时刻与序号。
*/
void UltrasonicTask_GetReading(HCSR04_Channel_t channel, HCSR04_Reading_t *reading)
{
    if (reading == NULL || channel >= HCSR04_CHANNEL_COUNT) return;
    taskENTER_CRITICAL();
    *reading = latest[channel];
    taskEXIT_CRITICAL();
}

/*
  函数说明: 每 50 ms 推进非阻塞测距，按探头允许间隔更新数据，不执行避障决策。
  调用示例: 由 CubeMX 创建的 StartUltrasonicTask 调用 UltrasonicTask_Run(argument);
  参数意义: argument 为任务或定时器参数，当前未使用。
*/
void UltrasonicTask_Run(void *argument)
{
    uint32_t wake = osKernelGetTickCount();
    HCSR04_Channel_t channel = HCSR04_FRONT;
    HCSR04_Reading_t sample;
    uint8_t pending = 0U;
    (void)argument;
    for (;;)
    {
        if (ready)
        {
            if (pending && HCSR04_Poll(&sample))
            {
                taskENTER_CRITICAL();
                sample.sequence = latest[channel].sequence + 1U;
                latest[channel] = sample;
                /* 序号最后写入，Watch 看到序号变化即表示该通道有一帧新数据。 */
                ultrasonic_debug_readings[channel].status = sample.status;
                ultrasonic_debug_readings[channel].distance_mm = sample.distance_mm;
                ultrasonic_debug_readings[channel].timestamp_ms = sample.timestamp_ms;
                ultrasonic_debug_readings[channel].sequence = sample.sequence;
                if (request_remaining != 0U)
                {
                    /* 此次请求最多 3 帧；消费者即使暂时没运行也不会丢中间帧。 */
                    if (request_count < 3U)
                    {
                        request_samples[request_write_index] = sample;
                        request_write_index =
                            (uint8_t)((request_write_index + 1U) % 3U);
                        ++request_count;
                    }
                    --request_remaining;
                    if (request_remaining == 0U)
                    {
                        scan_enabled = 0U;
                        focus_channel = HCSR04_CHANNEL_COUNT;
                    }
                }
                taskEXIT_CRITICAL();
                pending = 0U;
                measurement_active = 0U;
                channel = (HCSR04_Channel_t)(((uint8_t)channel + 1U) %
                                              (uint8_t)HCSR04_CHANNEL_COUNT);
            }
            if (!pending)
            {
                taskENTER_CRITICAL();
                if (scan_enabled != 0U)
                {
                    if (focus_channel < HCSR04_CHANNEL_COUNT) channel = focus_channel;
                    else if (front_priority || front_only) channel = HCSR04_FRONT;
                    pending = HCSR04_Start(channel);
                    measurement_active = pending;
                }
                taskEXIT_CRITICAL();
            }
        }
        wake += ULTRASONIC_TASK_PERIOD_MS;
        if ((int32_t)(wake - osKernelGetTickCount()) <= 0)
            wake = osKernelGetTickCount() + ULTRASONIC_TASK_PERIOD_MS;
        osDelayUntil(wake);
    }
}
