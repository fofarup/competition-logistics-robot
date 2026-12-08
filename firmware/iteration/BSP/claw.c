/*
  程序说明: FashionStar 单总线夹爪舵机，发送单圈绝对角度并使用极速模式，不读取反馈。
  软件环境: Keil MDK / ARM Compiler 5.06u7，STM32Cube HAL，FreeRTOS CMSIS-RTOS2。
  硬件环境: STM32F407ZET6；PB10/USART3_TX 接舵机总线，PD9/USART3_RX 接 OPS9。
  日    期: 2026-10-25
*/

#include "claw.h"

#include <math.h>

#include "usart3_tx_mux.h"

#define CLAW_COMMAND_SET_ANGLE       (0x08U)
#define CLAW_COMMAND_CONTENT_SIZE    (7U)
#define CLAW_COMMAND_FRAME_SIZE      (12U)
#define CLAW_UART_WAIT_MS            (50U)

/* 协议的两字节数据均为小端，与上位机 USART6 的大端字段分别处理。 */
static void Claw_WriteU16(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
}

/*
  函数说明: 发出 0x08 单圈角度指令，时间字段固定为 0，使用舵机极速模式。
            发送完成后立即返回，不等待舵机运动结束。
  参数意义: angle_deg 为相对舵机内部零位的绝对角度，范围 -180～180 度。
  调用示例: Claw_SetAngle(90.0f);
  对应报文: 12 4C 08 07 00 84 03 00 00 00 00 F4（ID 0，90 度，极速模式）。
*/
HAL_StatusTypeDef Claw_SetAngle(float angle_deg)
{
    uint8_t frame[CLAW_COMMAND_FRAME_SIZE];
    uint8_t index;
    uint8_t checksum = 0U;
    float raw_angle;
    int16_t position;

    /* 参数错误时拒绝发令，不静默夹紧到另一角度；中断中也不允许等待串口。 */
    if (!isfinite(angle_deg) ||
        (angle_deg < CLAW_MIN_ANGLE_DEG) ||
        (angle_deg > CLAW_MAX_ANGLE_DEG) ||
        (__get_IPSR() != 0U))
    {
        return HAL_ERROR;
    }

    /* 角度直接乘 10，按最近的 0.1 度编码；负角度使用 int16 二进制补码。 */
    raw_angle = angle_deg * 10.0f;
    position = (int16_t)((raw_angle >= 0.0f) ?
                        (raw_angle + 0.5f) : (raw_angle - 0.5f));
    frame[0] = 0x12U;
    frame[1] = 0x4CU;
    frame[2] = CLAW_COMMAND_SET_ANGLE;
    frame[3] = CLAW_COMMAND_CONTENT_SIZE;
    frame[4] = CLAW_SERVO_ID;
    Claw_WriteU16(&frame[5], (uint16_t)position);
    /* FashionStar 官方 SDK 的 0x08 指令以 interval=0 请求极速运动。 */
    Claw_WriteU16(&frame[7], 0U);
    /* 功率字段为 0：按舵机已保存的功率保护阈值执行，不改写舵机参数。 */
    Claw_WriteU16(&frame[9], 0U);
    for (index = 0U; index < CLAW_COMMAND_FRAME_SIZE - 1U; ++index)
    {
        checksum = (uint8_t)(checksum + frame[index]);
    }
    frame[CLAW_COMMAND_FRAME_SIZE - 1U] = checksum;

    /* 夹爪与 OPS 修正共用发送锁，只接通 PB10；50 ms 是抢锁等待上限，不是运动时间。 */
    return USART3TxMux_Transmit(USART3_TX_CLAW, frame, sizeof(frame), CLAW_UART_WAIT_MS);
}
