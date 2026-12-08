#include "usart_sr_task.h"
#include "fashion_star_uart_servo.h"
#include "user_uart.h"
#include "tim.h"
#include "arm_control.h"


// Buffer size definition
#define BUFF_SIZE 50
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

typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} armCommand_t;

armCommand_t arm_move;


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
	// ??DMA????????????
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


static uint8_t chassis_finish_data[10]={0xFF, 0x11, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE};
// UART RX事件回调函数
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) 
{
    if (huart->Instance == USART2) {   

        uint8_t activeBuffer = g_uart_rxbuff1.activeBuffer;
        memcpy(g_uart_rxbuff1.rxbuff[activeBuffer], rx_buff1, Size);	
        memcpy(u2_data, rx_buff1, SIZE_10);			
			  g_uart_rxbuff1.rxcount[activeBuffer] = Size;
        // Copy received data to the active buffer
           if(u2_data[0]==0XFF&& u2_data[9]==0xFE&&u2_data[1]==0X01)
						{
							   send_data(&huart3,u2_data);
            }
        g_uart_rxbuff1.activeBuffer ^= 1;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_buff1, BUFF_SIZE);
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    }
	
	else if (huart->Instance == USART3) 
		{    
			 uint8_t activeBuffer = g_uart_rxbuff2.activeBuffer;
			 memcpy(g_uart_rxbuff2.rxbuff[activeBuffer], rx_buff2, Size);
		   memcpy(u3_data,rx_buff2, SIZE_10); // ??10??
		   g_uart_rxbuff2.rxcount[activeBuffer] = Size;
			 if(u3_data[0]==0xFF&& u3_data[9]==0xFE)
			{
				if(u3_data[1]==0x11)
				{
				  send_data(&huart2,u3_data);
					
					//memset(u3_data,0,10);
					
				}
			}
        g_uart_rxbuff2.activeBuffer ^= 1;
        // 重新启动DMA接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3, rx_buff2, BUFF_SIZE);
        __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
    }
}



void analysis_data(void)//上位机控制机械臂
{
    //判断帧头
     if(u2_data[0]==0XFF&& u2_data[9]==0xFE)
			{
          if(u2_data[1]==0X02&&u2_data[2]==0X01)   
					{
						 uint16_t x_temp=0,y_temp=0,z_temp=0;
					
						 x_temp=(u2_data[3]<<8)|u2_data[4];
						 arm_move.x = (uint16_t)x_temp;
						
						
						 y_temp=(u2_data[5]<<8)|u2_data[6];
						 arm_move.y= (uint16_t)y_temp;
						
						 z_temp=(u2_data[7]<<8)|u2_data[8];
						 arm_move.z= (uint16_t)z_temp;
						 
						
						 //uint8_t arm_finish_data[10]={0xFF, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE};
						 
					   implement_xyz(arm_move.x,arm_move.y,arm_move.z);
						
						 uint8_t arm_finish_data[5]={0xFF, 0x10, 0x01, 0x00, 0x00};
						 //osDelay(1);
		         HAL_UART_Transmit_DMA(&huart2,arm_finish_data,5);
			       osDelay(1);

						 memset(u2_data,0,10);

						
						//机械臂回传确认帧
					}
					else if(u2_data[1]==0X02&&u2_data[2]==0X02) 
					{
					   uint16_t Clamps;
						 
						
						 Clamps=(u2_data[3]<<8)|u2_data[4];
				
					   
						 servo_claw((int16_t)Clamps);
						 uint8_t claw_finish_data[5]={0xFF, 0x15, 0x01, 0x00, 0x00};
						 //osDelay(1);
		         HAL_UART_Transmit_DMA(&huart2,claw_finish_data,5);
						 osDelay(1);
						 
						 memset(u2_data,0,10);
					}
					else if(u2_data[1]==0X02&&u2_data[2]==0X03) 
					{
					   int16_t Gimbal;
						 
						 Gimbal=(u2_data[3]<<8)|u2_data[4];
					   
//						  if(Gimbal>=135) Gimbal=135;
//						  if((int16_t)Gimbal<=-135) Gimbal=-135;
						
						 FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, Gimbal, 500, 200, 400, 0, 0);
						 uint8_t Gimbal_finish_data[5]={0xFF, 0x20, 0x01, 0x00, 0x00};
						 //osDelay(1);
		         HAL_UART_Transmit_DMA(&huart2,Gimbal_finish_data,5);
						 osDelay(1);
						 memset(u2_data,0,10);
					}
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
void get_material_wuliao(void)
{
    float x = X_GROUND;
    float y = Y_MIDDLE;
    const float move_time_s = 1.0f;
    
    // 根据位置选择Y坐标
    // 移动到物料上方
    if (implement_xyz_timed(x, y, HEIGHT_HOVER, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
    
    // 下降到物料位置
    if (implement_xyz_timed(x, y, Z_WULIAO, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
    
    // 抓取物料
    servo_claw(80);
    osDelay(200);
    
    // 提升到安全高度
    if (implement_xyz_timed(X_CAR, -90, Z_SAFE, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
    
    // 移动到车上位置
    if (implement_xyz_timed(X_CAR, -90, HEIGHT_HOVER, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
    
    // 释放物料
    servo_claw(50);
    osDelay(200);
    
    // 提升到安全高度
    if (implement_xyz_timed(X_CAR, -90, Z_SAFE, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
    servo_claw(0);
		
		
   
}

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
    //osDelay(200);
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
 * @brief 抓取右侧物料并放到小车位置
 *
 * 右侧物料坐标：X_SIDE=170 mm，Y_RIGHT=110 mm。
 * 每个末端移动均使用统一时间接口；失败时立即退出，不继续夹爪动作。
 */
void get_material_right(void)
{
    const float move_time_s = 1.2f;
    const float x = X_SIDE;
    const float y = Y_RIGHT;

    // 右侧物料上方
    if (implement_xyz_timed(x, y, HEIGHT_HOVER, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }

    // 下降到右侧物料位置
    if (implement_xyz_timed(x, y, HEIGHT_GROUND, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }

    // 夹取
    servo_claw(80);
    osDelay(200);

    // 抬升到安全高度
    if (implement_xyz_timed(X_CAR, -90, Z_SAFE, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }

    // 移动到小车放置位置
    if (implement_xyz_timed(X_CAR, -90, HEIGHT_HOVER, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }

    // 松开物料
    servo_claw(50);
    osDelay(200);

    // 离开放置点，回到安全高度
    if (implement_xyz_timed(X_CAR, -90, Z_SAFE, move_time_s) !=
        ARM_CONTROL_OK)
    {
        return;
    }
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
    if(is_stack) 
		{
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
	
  implement_xyz(0,-70,50);
	servo_claw(80);
	FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 130, 500, 200, 400, 0, 0);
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
int PC6_STATE=0;

void parse_uart_command(uint8_t cmd, uint8_t sub_cmd)
{
    // 定义回传确认指令
    uint8_t confirm_data[SIZE_10] ={0xFF, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFE};

    
    switch(cmd)
    {
        case 0x01: // 控制机械臂抓取物料盘上的物料
            // 抓取物料盘上的物料
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 90, 500, 200, 400, 0, 0);
            get_material_wuliao();  
				      FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 0, 500, 200, 400, 0, 0);
            get_material_wuliao();  
				    FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90, 500, 200, 400, 0, 0);
            get_material_wuliao();  
				  
            
					  u3_data_turn[1]=0xaa;
						u3_data_turn[2]=0xaa;
            // 回传确认指令
           
            send_data(&huart3, confirm_data);
            break;
            
        case 0x02: // 先从车上抓取物料放置地面上，再抓取地面上的物料
            // 从车上抓取物料放置地面上（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
          
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -45, 500, 200, 400, 0, 0); 
				put_material(POS_MIDDLE, 0);  // 放置到中间地面
             // 放置到左侧地面
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90, 500, 200, 400, 0, 0);
				put_material(POS_LEFT, 0);   
          
            FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -135, 500, 200, 400, 0, 0); 
				put_material(POS_RIGHT, 0);   // 放置到右侧地面
            // 抓取地面上的物料（中左右）
					FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 90, 500, 200, 400, 0, 0);
            get_material(POS_MIDDLE);  // 从中间位置抓取物料
					FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 0, 500, 200, 400, 0, 0);
            get_material(POS_LEFT);    // 从左侧位置抓取物料
					FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90, 500, 200, 400, 0, 0);
            get_material(POS_RIGHT);   // 从右侧位置抓取物料
            
					  u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            // 回传确认指令
           
            send_data(&huart3, confirm_data);
            break;
            
        case 0x03: // 从车上抓取物料放置地面上（中左右）
            // 从车上抓取物料放置地面上（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 90, 500, 200, 400, 0, 0);
            put_material(POS_MIDDLE, 0);  // 放置到中间地面
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, 0, 500, 200, 400, 0, 0);
            put_material(POS_LEFT, 0);    // 放置到左侧地面
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90, 500, 200, 400, 0, 0);
            put_material(POS_RIGHT, 0);   // 放置到右侧地面
				
            
				   	u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            // 回传确认指令
            
            send_data(&huart3, confirm_data);
            break;
            
        case 0x04: // 依次码垛（中左右）
            // 依次码垛（中左右）
            // 注意：put_material函数已经包含了从车上抓取物料的逻辑
				FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -45, 500, 200, 400, 0, 0);
            put_material(POS_MIDDLE, 1);  // 在中间位置码垛
					FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -90, 500, 200, 400, 0, 0);
            put_material(POS_LEFT, 1);    // 在左侧位置码垛
			  FSUS_SetServoAngleByVelocity(&FSUS_usart1, 3, -135, 500, 200, 400, 0, 0);
            put_material(POS_RIGHT, 1);   // 在右侧位置码垛
				 
				   	u3_data_turn[1]=0;
						u3_data_turn[2]=0;
            
            // 回传确认指令
            
            send_data(&huart3, confirm_data);
            break;
            
        default: jixiebi_init();
            break;
    }
}
extern void usart_sr_task(void const * argument) 
{
    usart_init();
	  
    vTaskDelay(10);
    
	  jixiebi_init();
	  static uint8_t CAR_GO_data[5]={0xFF, 0x22, 0x01, 0x00, 0x00};
		
//	  while(PC6_STATE==0)
//		{
//		PC6_STATE=HAL_GPIO_ReadPin(GPIOC,GPIO_PIN_6);
//		}
//	  HAL_UART_Transmit_DMA(&huart2,CAR_GO_data,5);
	  
	
	   
    while (1) { 
         
			   //analysis_data();
      //get_material_wuliao();
			//get_material(POS_MIDDLE);
			get_material_right();
    }
}
