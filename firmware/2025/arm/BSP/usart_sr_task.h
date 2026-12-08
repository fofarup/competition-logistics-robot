#ifndef _UART_TASK_H_
#define _UART_TASK_H_
#include <string.h>
#include "main.h"
#include "usart.h"
#include "cmsis_os.h"
#include <math.h>

#define USART_REC_LEN   200                     /* 串口最大接收字节数 200 */
#define USART_EN_RX     1                       /* 使能：1/禁止：0，默认1使能 */
#define RXBUFFERSIZE    1                       /* 接收缓冲区大小 */

/* 位置宏定义 */
#define POS_MIDDLE      0                       /* 中间位置 */
#define POS_LEFT        1                       /* 左侧位置 */
#define POS_RIGHT       2                       /* 右侧位置 */

/* 高度宏定义 */
#define HEIGHT_GROUND   -100                    /* 地面高度 */
#define HEIGHT_STACK    -30                     /* 码垛高度 */
#define HEIGHT_HOVER    0                       /* 悬停高度 */
#define HEIGHT_SAFE     90                      /* 安全高度 */

/* 坐标宏定义 */
#define X_GROUND        150                     /* 地面X坐标 */

#define X_SIDE          170                     /* 左右侧X坐标 */
#define X_CAR           -20                     /* 车上X坐标 */
#define Y_MIDDLE        0                       /* 中间Y坐标 */
#define Y_LEFT          -110                    /* 左侧Y坐标 */
#define Y_RIGHT         110                     /* 右侧Y坐标 */
#define Z_SAFE          110                      /* 安全Z坐标 */
#define Z_WULIAO         0                     /* 物料盘Z坐标 */

void servo_usart(uint8_t id,float angle);
extern void usart_sr_task(void const * argument);
void demo_setAngle_MultiServo_1(void);
void usart_init(void);

void send_data(UART_HandleTypeDef *huart, uint8_t *Data);//串口发送函数 &huart2--串口2 &huart3--串口3

void jixiebi_init(void);
void get_material_wuliao(void);
void analysis_data(void);

/* 抽象的物料操作函数 */
/**
 * @brief 从指定位置抓取物料
 * @param position: 位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @example: get_material(POS_MIDDLE); // 从中间位置抓取物料
 */
void get_material(uint8_t position);

/* 只抓取右侧物料，并将物料搬到小车位置。 */
void get_material_right(void);

/**
 * @brief 放置物料到指定位置
 * @param position: 位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param is_stack: 是否码垛 (0:放地面, 1:码垛)
 * @example: put_material(POS_RIGHT, 0); // 放置物料到右侧地面
 * @example: put_material(POS_LEFT, 1);  // 在左侧进行码垛
 */
void put_material(uint8_t position, uint8_t is_stack);

/**
 * @brief 完成从一个位置到另一个位置的物料搬运任务
 * @param from_pos: 起始位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param to_pos: 目标位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param is_stack: 是否码垛 (0:放地面, 1:码垛)
 * @example: transfer_material(POS_LEFT, POS_RIGHT, 0); // 从左侧抓取物料放置到右侧地面
 */
void transfer_material(uint8_t from_pos, uint8_t to_pos, uint8_t is_stack);
//物料盘
uint8_t servo_rotate(uint8_t servo_id, float target_angle, uint16_t velocity, 
                    uint16_t acc_time, uint16_t dec_time, uint16_t servo_power,
                    uint8_t query_angle, uint16_t wait_time);
void demo_servo_rotate(void);

/*蓝舵机机械臂*/

void servo_claw(float angle);
void parse_uart_command(uint8_t cmd, uint8_t sub_cmd);

#endif
