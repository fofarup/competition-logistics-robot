#include "usart3_tx_mux.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "usart.h"

#define USART3_TX_TIMEOUT_MS       (10U)
#define USART3_CLAW_TX_TIMEOUT_MS  (50U)
#define USART3_TX_MAX_FRAME_SIZE   (12U)
#define USART3_CLAW_GAP_MS          (5U)
#define USART3_OPS_GAP_MS          (10U)

/* 静态互斥锁不占用运行时堆；FreeRTOS 互斥锁自带优先级继承。 */
static StaticSemaphore_t tx_mutex_storage;
static SemaphoreHandle_t tx_mutex;
static uint8_t tx_valid[2];
static uint32_t last_tx_end_ms[2];
volatile USART3TxDebug_t usart3_tx_debug;

/*
 * 只让目标引脚接入 USART3_TX，另一引脚保持输入。
 * PD8 上拉让 RS232 芯片的发送输入保持串口空闲高电平；PB10 高阻释放舵机总线。
 * 两条线在物理上分开；不要把 PD8、PB10 或两设备的信号线短接。
 */
static void USART3TxMux_Select(USART3TxTarget_t target)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_8;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOD, &gpio);

    if (target != USART3_TX_IDLE)
    {
        gpio.Mode = GPIO_MODE_AF_PP;
        gpio.Pin = (target == USART3_TX_CLAW) ? GPIO_PIN_10 : GPIO_PIN_8;
        gpio.Pull = (target == USART3_TX_CLAW) ? GPIO_NOPULL : GPIO_PULLUP;
        HAL_GPIO_Init((target == USART3_TX_CLAW) ? GPIOB : GPIOD, &gpio);
    }
}

void USART3TxMux_InitPins(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    USART3TxMux_Select(USART3_TX_IDLE);
}

HAL_StatusTypeDef USART3TxMux_Transmit(USART3TxTarget_t target,
                                     const uint8_t *data, uint16_t size,
                                     uint32_t wait_ms)
{
    uint32_t device;
    uint32_t gap_ms;
    uint32_t wait_start_ms;
    TickType_t wait_ticks;
    HAL_StatusTypeDef status;

    if ((target != USART3_TX_CLAW && target != USART3_TX_OPS) ||
        data == NULL || size == 0U || size > USART3_TX_MAX_FRAME_SIZE ||
        __get_IPSR() != 0U || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING ||
        huart3.Instance != USART3 || huart3.Init.BaudRate != 115200U ||
        huart3.Init.WordLength != UART_WORDLENGTH_8B ||
        huart3.Init.StopBits != UART_STOPBITS_1 ||
        huart3.Init.Parity != UART_PARITY_NONE ||
        huart3.Init.Mode != UART_MODE_TX_RX ||
        huart3.Init.HwFlowCtl != UART_HWCONTROL_NONE)
    {
        return HAL_ERROR;
    }

    /* 首次创建也串行化；临界区内只有静态对象初始化，不等待、不发字节。 */
    taskENTER_CRITICAL();
    if (tx_mutex == NULL)
        tx_mutex = xSemaphoreCreateMutexStatic(&tx_mutex_storage);
    taskEXIT_CRITICAL();
    if (tx_mutex == NULL) return HAL_ERROR;

    wait_start_ms = HAL_GetTick();
    wait_ticks = pdMS_TO_TICKS(wait_ms);
    if (wait_ms != 0U && wait_ticks == 0U) wait_ticks = 1U;
    if (xSemaphoreTake(tx_mutex, wait_ticks) != pdTRUE)
    {
        ++usart3_tx_debug.busy_count;
        return HAL_BUSY;
    }

    device = (target == USART3_TX_CLAW) ? 0U : 1U;
    gap_ms = (target == USART3_TX_CLAW) ? USART3_CLAW_GAP_MS : USART3_OPS_GAP_MS;
    status = HAL_BUSY;
    /* 各设备只收到自己的帧，因此分别计算 5/10 ms 的帧间隔。 */
    while (tx_valid[device] != 0U &&
           (uint32_t)(HAL_GetTick() - last_tx_end_ms[device]) < gap_ms)
    {
        if ((uint32_t)(HAL_GetTick() - wait_start_ms) >= wait_ms)
            goto release;
        vTaskDelay(1U);
    }

    /* 上次超时后也必须等 TC，避免在残余字节尚未发完时接入另一条线。 */
    if (huart3.gState != HAL_UART_STATE_READY ||
        __HAL_UART_GET_FLAG(&huart3, UART_FLAG_TC) == RESET)
        goto release;

    usart3_tx_debug.active_target = target;
    USART3TxMux_Select(target);
    /* 底盘发 OPS 帧最多占用 10 ms；夹爪沿用原 50 ms，兼容较低优先级任务被抢占。 */
    status = HAL_UART_Transmit(&huart3, data, size,
                              (target == USART3_TX_CLAW) ? USART3_CLAW_TX_TIMEOUT_MS : USART3_TX_TIMEOUT_MS);
    /* HAL_OK 已等到最后停止位；出错也及时释放引脚，不重置 UART 或 PD9 接收。 */
    USART3TxMux_Select(USART3_TX_IDLE);
    usart3_tx_debug.active_target = USART3_TX_IDLE;
    last_tx_end_ms[device] = HAL_GetTick();
    tx_valid[device] = 1U;
    if (status == HAL_OK)
    {
        if (target == USART3_TX_CLAW) ++usart3_tx_debug.claw_tx_count;
        else ++usart3_tx_debug.ops_tx_count;
    }

release:
    usart3_tx_debug.last_target = target;
    usart3_tx_debug.last_status = status;
    if (status == HAL_BUSY) ++usart3_tx_debug.busy_count;
    else if (status != HAL_OK) ++usart3_tx_debug.error_count;
    (void)xSemaphoreGive(tx_mutex);
    return status;
}
