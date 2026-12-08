#ifndef MYTASK_H
#define MYTASK_H
#include "struct_typedef.h"
#include "PID.h"

#define D 76
#define Pi 3.141592653589
#define mm2angle 360/(Pi*D)
#define red 35
#define green 155
#define blue 275

typedef struct{
	float x_set;
	float y_set; 
	float yaw_set;
	float tar_pos[4];
	float yaw_real;	
}classis_move_t;

typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} chassisCommand_t;

struct move_i
{
	float x;
	float y;
	float yaw;
};

struct pos_correct
{
	float x;
	float y;
	float yaw;
};
extern uint8_t color_shunxu[6];
extern float yaw;
extern float motor_current_output[4];
extern float CAM_X,CAM_Y;
extern float smoothed_x , smoothed_y , smoothed_yaw;
extern uint8_t time_flag;
extern uint8_t uart_flag;

void motor_task (void const *pvParameters);
void gimbal_task (void const *pvParameters);

void main_task (void const *pvParameters);


void arm_move(float angle_1,float angle_2,uint8_t state_1,uint8_t state_2);//state_1：驱动机械臂下舵机（0为朝前，1为朝后）  state_2：驱动爪子下舵机（0为收拢，1为张开）  angle_1：机械臂上下圈数  angle_2：转盘处转动角度
void shijue(uint8_t mode);
void goal_task(void);
void mode_choose(uint8_t mode);    //模式选择
void corret(uint8_t state,float high,uint8_t times) ;             //视觉定位
void my_destory(void);


void move_set2(float x, float y, float yaw_t, float max_vel, float max_acc, float max_jerk);

void paotu_without_clear(void);
void analysis_move_data(void);


#endif

