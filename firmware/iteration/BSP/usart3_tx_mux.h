/* USART3 两路发送仲裁：PB10 接夹爪，PD8 经 RS232 转换接 OPS_RX，PD9 始终接收 OPS。 */
#ifndef USART3_TX_MUX_H
#define USART3_TX_MUX_H

#include "stm32f4xx_hal.h"

typedef enum
{
    USART3_TX_IDLE = 0U,
    USART3_TX_CLAW,
    USART3_TX_OPS
} USART3TxTarget_t;

typedef struct
{
    USART3TxTarget_t active_target; /* 发送期间的目标；空闲时为 IDLE。 */
    USART3TxTarget_t last_target;
    HAL_StatusTypeDef last_status;
    uint32_t claw_tx_count;
    uint32_t ops_tx_count;
    uint32_t busy_count;
    uint32_t error_count;
} USART3TxDebug_t;

extern volatile USART3TxDebug_t usart3_tx_debug;

/* 只在 USART3 的 MSP 初始化中调用；不创建任务资源、不改动 PD9。 */
void USART3TxMux_InitPins(void);

/*
 * 只允许任务调用。共用带优先级继承的互斥锁，每次完整发送一帧。
 * wait_ms=0：忙时立即返回 HAL_BUSY，供底盘周期任务使用；夹爪可有限等待。
 * 115200/8N1，最大 12 字节；本接口不等待舵机到位，不终止 USART3 接收。
 * 所有 USART3 发送必须经过本接口，不得另外直接调用 HAL_UART_Transmit。
 */
HAL_StatusTypeDef USART3TxMux_Transmit(USART3TxTarget_t target,
                                     const uint8_t *data, uint16_t size,
                                     uint32_t wait_ms);

#endif /* USART3_TX_MUX_H */
