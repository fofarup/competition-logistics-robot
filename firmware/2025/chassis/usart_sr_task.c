#include "usart_sr_task.h"
#include "fashion_star_uart_servo.h"
#include "user_uart.h"
#include "tim.h"
#include "arm_control.h"


// Buffer size definition
#define BUFF_SIZE 100
#define SIZE_10 10


// UART RX structure
struct UART_RX {
    uint8_t rxbuff[2][BUFF_SIZE];  // Double buffer
    uint8_t activeBuffer;
    uint8_t rxcount[2];
};

// 外部 UART 和 DMA 句柄
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern DMA_HandleTypeDef hdma_usart3_tx;
extern Usart_DataTypeDef FSUS_usart1;
extern TIM_HandleTypeDef htim2;


// Global UART RX buffer
struct UART_RX g_uart_rxbuff1;
struct UART_RX g_uart_rxbuff2;
uint8_t rx_buff1[BUFF_SIZE],rx_buff2[BUFF_SIZE];

uint8_t u2_data[SIZE_10],u3_data[SIZE_10],u3_data_turn[SIZE_10];






//绿舵机机械臂



void demo_setAngle_MultiServo_1(void)
{
	
	
}

void usart_init(void)
{
	// Initialize DMA reception
	User_Uart_Init(&huart1);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buff1, BUFF_SIZE);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buff2, BUFF_SIZE);  
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); 
	__HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT); 
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

void send_data(UART_HandleTypeDef *huart, uint8_t *Data)//串口发送函数 &huart2--串口2 &huart3--串口3
{
	HAL_UART_Transmit_DMA(huart,Data,SIZE_10);
}


void servo_claw(float angle)   //夹爪
{

    float compare = angle * (2000 / 270) + 500;
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, compare);

}



// UART RX事件回调函数
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) 
{
    if (huart->Instance == USART2) {    
        // Copy received data to the active buffer
//        uint8_t activeBuffer = g_uart_rxbuff1.activeBuffer;
//        memcpy(g_uart_rxbuff1.rxbuff[activeBuffer], rx_buff1, Size);
//		    memcpy(u2_data, rx_buff1, SIZE_10);
//        g_uart_rxbuff1.rxcount[activeBuffer] = Size;

//        // Transmit data from the active buffer
////        HAL_UART_Transmit_DMA(&huart2, g_uart_rxbuff1.rxbuff[activeBuffer], g_uart_rxbuff1.rxcount[activeBuffer]);
////		HAL_UART_Transmit_DMA(&huart2,u2_data, SIZE_10);
//		    send_data(&huart3,u2_data);
//		
//        // Switch to the next buffer
//        g_uart_rxbuff1.activeBuffer ^= 1;

//        // Restart DMA reception
//        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buff1, BUFF_SIZE);
//        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
	
	else if (huart->Instance == USART3) {    
        // 确保接收到完整的数据包(10字节)
        if(Size == SIZE_10) {
        
            // 处理机械臂控制指令(0x01-0x04)
          if(u3_data[1]>=0x01 && u3_data[1]<=0x04)
						{
						    u3_data_turn[1]=u3_data[1];
						  	u3_data_turn[2]=u3_data[2];
                
            }
        }

        // 重新启动DMA接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, u3_data, SIZE_10);
        __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
    }
}

/**
 * @brief 完成从一个位置到另一个位置的物料搬运任务
 * @param from_pos: 起始位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param to_pos: 目标位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param is_stack: 是否码垛 (0:放地面, 1:码垛)
 */
void transfer_material(uint8_t from_pos, uint8_t to_pos, uint8_t is_stack)
{
    // 从起始位置抓取物料
    get_material(from_pos);
    
    // 放置到目标位置
    put_material(to_pos, is_stack);
}

/* 抽象的物料操作函数 */

/**
 * @brief 从指定位置抓取物料
 * @param position: 位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 */
void get_material(uint8_t position)
{
    float x = X_GROUND;
    float y = Y_MIDDLE;
    
    // 根据位置选择Y坐标
    switch(position) {
        case POS_MIDDLE:
            y = Y_MIDDLE;
            break;
        case POS_LEFT:
            y = Y_LEFT;
            x = X_SIDE; // 左侧X坐标略有不同
            break;
        case POS_RIGHT:
            y = Y_RIGHT;
            x = X_SIDE; // 右侧X坐标略有不同
            break;
        default:
            y = Y_MIDDLE;
            break;
    }
    
    // 移动到物料上方
    implement_xyz(x, y, HEIGHT_HOVER);
    
    // 下降到物料位置
    implement_xyz(x, y, HEIGHT_GROUND);
    
    // 抓取物料
    servo_claw(80);
    osDelay(200);
    
    // 提升到安全高度
    implement_xyz(X_CAR, -90, Z_SAFE);
    
    // 移动到车上位置
    implement_xyz(X_CAR, -90, HEIGHT_HOVER);
    
    // 释放物料
    servo_claw(50);
    osDelay(200);
    
    // 提升到安全高度
    implement_xyz(X_CAR, -90, Z_SAFE);
		servo_claw(0);
}

/**
 * @brief 放置物料到指定位置
 * @param position: 位置 (POS_MIDDLE/POS_LEFT/POS_RIGHT)
 * @param is_stack: 是否码垛 (0:放地面, 1:码垛)
 */
void put_material(uint8_t position, uint8_t is_stack)
{
    float x = X_GROUND;
    float y = Y_MIDDLE;
    float z_target = HEIGHT_GROUND;
    
    // 根据位置选择Y坐标
    switch(position) {
        case POS_MIDDLE:
            y = Y_MIDDLE;
            break;
        case POS_LEFT:
            y = Y_LEFT;
            x = X_SIDE; // 左侧X坐标略有不同
            break;
        case POS_RIGHT:
            y = Y_RIGHT;
            x = X_SIDE; // 右侧X坐标略有不同
            break;
        default:
            y = Y_MIDDLE;
            break;
    }
    
    // 如果是码垛，调整高度
    if(is_stack) {
        z_target = HEIGHT_STACK;
    }
    
    // 从车上抓取物料
    implement_xyz(-50, -95, HEIGHT_HOVER);
    servo_claw(80);
    osDelay(200);
    implement_xyz(-50, -95, Z_SAFE);
    
    // 移动到目标位置上方
    if(is_stack) {
        implement_xyz(x, y, 50); // 码垛时先到稍高位置
    } else {
        implement_xyz(x, y, HEIGHT_HOVER);
    }
    
    // 下降到目标高度
    implement_xyz(x, y, z_target);
    
    // 释放物料
    servo_claw(0);
    osDelay(200);
    
    // 提升到安全高度
    implement_xyz(-50, -95, Z_SAFE);
}


void jixiebi_init(void)
{
	/*机械臂初始化*/
  implement_xyz(100,0,0);
	servo_claw(0);
}

void imply_blue(void)
{
	/*蓝色识别流程*/

}

/**
 * @brief 解析串口指令并执行相应的机械臂任务
 * @param cmd: 指令代码
 * @param sub_cmd: 子指令代码
 * @return 无
 */
void parse_uart_command(uint8_t cmd, uint8_t sub_cmd)
{
    // 定义回传确认指令
    uint8_t confirm_data[SIZE_10] = {0};
    confirm_data[0] = 0xFF;
    confirm_data[9] = 0xFE;
    
    switch(cmd)
    {
        case 0x01: // 控制机械臂抓取物料盘上的物料
            // 抓取物料盘上的物料
            get_material(POS_MIDDLE);  // 从中间位置抓取物料
            get_material(POS_LEFT);    // 从左侧位置抓取物料
            get_material(POS_RIGHT);   // 从右侧位置抓取物料
            
					  u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            // 回传确认指令
            confirm_data[1] = 0x10;
            send_data(&huart3, confirm_data);
            break;
            
        case 0x02: // 先从车上抓取物料放置地面上，再抓取地面上的物料
            // 从车上抓取物料放置地面上（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
            put_material(POS_MIDDLE, 0);  // 放置到中间地面
            put_material(POS_LEFT, 0);    // 放置到左侧地面
            put_material(POS_RIGHT, 0);   // 放置到右侧地面
            
            // 抓取地面上的物料（中左右）
            get_material(POS_MIDDLE);  // 从中间位置抓取物料
            get_material(POS_LEFT);    // 从左侧位置抓取物料
            get_material(POS_RIGHT);   // 从右侧位置抓取物料
            
					  u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            // 回传确认指令
            confirm_data[1] = 0x10;
            send_data(&huart3, confirm_data);
            break;
            
        case 0x03: // 从车上抓取物料放置地面上（中左右）
            // 从车上抓取物料放置地面上（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
            put_material(POS_MIDDLE, 0);  // 放置到中间地面
            put_material(POS_LEFT, 0);    // 放置到左侧地面
            put_material(POS_RIGHT, 0);   // 放置到右侧地面
            
				   	u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            // 回传确认指令
            confirm_data[1] = 0x10;
            send_data(&huart3, confirm_data);
            break;
            
        case 0x04: // 依次码垛（中左右）
            // 依次码垛（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
            put_material(POS_MIDDLE, 1);  // 在中间位置码垛
            put_material(POS_LEFT, 1);    // 在左侧位置码垛
            put_material(POS_RIGHT, 1);   // 在右侧位置码垛
				   
				   	u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            
            // 回传确认指令
            confirm_data[1] = 0x10;
            send_data(&huart3, confirm_data);
            break;
            
        default:
            break;
    }
}
extern void usart_sr_task(void const * argument) {
    usart_init();
	  
    vTaskDelay(10);
    jixiebi_init();
	//implement_xyz(150,0,90);//加工区中心点,车距边14cm
		//servo_claw(80);
	
    while (1) {  
	             parse_uart_command(u3_data_turn[1], u3_data_turn[2]);
		
//						
//			implement_xyz(150,0,-90);
//			//implement_xyz(150,0,150);
//			implement_xyz(-20,-90,90);
//			implement_xyz(-20,-90,0);
//			implement_xyz(-20,-90,90);
//			
//			FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 90 -5, 750, 200, 300, 0, 0);
//			
//			implement_xyz(150,0,-90);
//			//implement_xyz(150,0,150);
//			implement_xyz(-20,-90,90);
//			implement_xyz(-20,-90,0);
//			implement_xyz(-20,-90,90);
//			
//			FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 0 -5, 750, 200, 300, 0, 0);
//			
//			implement_xyz(150,0,-90);
//			//implement_xyz(150,0,150);
//			implement_xyz(-20,-90,90);
//			implement_xyz(-20,-90,0);
//			implement_xyz(-20,-90,90);
//			
//			FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90 -5, 750, 200, 300, 0, 0);
	
	
	
//        /*扫码信息*/
//        if(u3_data[1]==0x04)
//        {
//            switch(u3_data[2])
//            {
//                case 0x01:
//                    vTaskDelay(500);
//                    jixiebi_init();
//                    break;
//                case 0x02:
//                    vTaskDelay(500);
//                    servo_1(-90);
//                    break;
//                case 0x03:
//                    servo_1(-90);
//                    vTaskDelay(10);
//                    take_and_put(u3_data[3]);
//                    break;
//                case 0x04://蓝色识别
//                    imply_blue();
//                    vTaskDelay(100);
//                    break;
//                default:
//                    break;
//            }
//            u3_data[1]=0x00;
//            u3_data[2]=0x00;
//        }
//        //08
//        else if(u3_data[1]==0x05)
//        {
//            vTaskDelay(500);
//            put_order_arr_1[0]=u3_data[3];
//            put_order_arr_1[1]=u3_data[4];
//            put_order_arr_1[2]=u3_data[5];
//            put_order_arr_2[0]=u3_data[6];
//            put_order_arr_2[1]=u3_data[7];
//            put_order_arr_2[2]=u3_data[8];
//            switch(u3_data[2])
//            {
//                case 0x01:
//                    put_groud(put_order_arr_1,1);
//                    vTaskDelay(1000);
//                    get_groud(put_order_arr_1);
//                    break;
//                case 0x02:
//                    put_groud(put_order_arr_2,1);
//                    vTaskDelay(1000);
//                    get_groud(put_order_arr_2);
//                    break;
//                case 0x03:
//                    put_groud(put_order_arr_1,1);
//                    break;
//                case 0x04:
//                    put_groud(put_order_arr_2,2);
//                    break;
//                default:
//                    break;
//            }
//            u3_data[1]=0x00;
//            u3_data[2]=0x00;
//            u3_data[1]=0x08;
//            send_data(&huart3,u3_data);
//            send_data(&huart3,u3_data);
//        }
//        vTaskDelay(10);
    }
}