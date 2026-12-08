#ifndef PID_H
#define PID_H
#include "struct_typedef.h"

#include "mytask.h"
#include "cmsis_os.h"
#include "main.h"
#include "CAN_receive.h"
#include "usart.h"


#include "math.h"

#define CURRENT_MAX  10000.0f
#define CURRENT_MIN  50.0f
#define SPEED_LEFT  6000.0f
#define MAX1  8000;



#define POS_MIN  200.0f


typedef struct {
    float start_pos;    // 起始位置
    float target_pos;   // 目标位置
    float current_pos;  // 当前位置
    float max_vel;      // 最大速度
    float max_acc;      // 最大加速度
    float max_jerk;     // 最大加加速度
    // 运动参数
    
    float max_yaw_vel;   // 最大旋转速度 (deg/s)
    float max_yaw_acc;   // 最大旋转加速度 (deg/s2)
    // 内部状态
    float current_vel;
    float current_acc;
    float t;            // 当前时间
}S_Curve_Controller;


typedef enum {
    ACCELERATION,  // 加速阶段
    CONSTANT,      // 匀速阶段
    DECELERATION   // 减速阶段
} MotionPhase;

typedef struct{

	float target;
	float feedback;
	
	float kp;
	float ki;
	float kd;
	
	float integral;
	float err[3];

	float output;

}PID;


void PID_init(PID *pid,float init_pid[3]);
float PID_Cal(PID *pid,float fdbck,float set);
float PID_Cal_Pos(PID *pid_0,PID *pid_1,float fdbck,float set, uint8_t pid_pid_pos_1_flag);
float PID_Cal_Pos1(PID *pid_1,float fdbck,float set);  //用来区别模糊pid的位置环
float PID_Cal_w(PID *pid,float fdbck,float set);
void S_Curve_Init(S_Curve_Controller* ctrl, 
                 float start, float target, 
                 float max_v, float max_a, float max_j);
float S_Curve_Update(S_Curve_Controller* ctrl, float dt);

void Current_Limit(float motor_current_output[4]);
void Speed_Limit(float motor_pos_output[4]);
void Current_Limit_left(float *motor_current_output);
void Speed_Limit_left(float *motor_Speed_output);

void Speed_Limit1(float motor_pos_output1[4],float motor_pos_output2,float motor_pos_output3,uint8_t id,float yaw);
float Speed_Limit2(float motor_pos_output1,float motor_pos_output2,float motor_pos_output3);




#endif
