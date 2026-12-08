#include "PID.h"
#include "stdlib.h"
#include "stdio.h"

uint16_t POS_MAX = 8000;

void PID_init(PID *pid,float init_pid[3])
{
	
	pid->kp=init_pid[0];
	pid->ki=init_pid[1];
	pid->kd=init_pid[2];
	pid->output=0.0f;
	pid->err[0]=pid->err[1]=pid->err[2]=0.0f;
	pid->integral=0.0f;
//	pid_speed->kperr[0]=pid_speed->kperr[1]=pid_speed->kperr[2]=0.0f;


//	pid_pos->kperr[0]=pid_pos->kperr[1]=pid_pos->kperr[2]=0.0f;
	
}





float PID_Cal(PID *pid,float fdbck,float set)
{
	
	pid->err[2] = pid->err[1];
	pid->err[1] = pid->err[0];	
	pid->target = set;
	pid->feedback = fdbck;	
	pid->err[0] = set - fdbck;
	pid->integral+=pid->err[0];
	pid->output =pid->kp*pid->err[0]+pid->ki*pid->integral+pid->kd*(pid->err[0]-pid->err[1]);

//电流限幅
	
	return pid->output;
}


float PID_Cal_w(PID *pid,float fdbck,float set)
{
	if(set==0)
	{	
		if(fdbck>270&&fdbck<=360)
		fdbck=fdbck-360;
		pid->err[2] = pid->err[1];
		pid->err[1] = pid->err[0];	
		pid->target = set;
		pid->feedback = fdbck;	
		pid->err[0] = set - fdbck;
		pid->integral+=pid->err[0];
		pid->output =pid->kp*pid->err[0]+pid->ki*pid->integral+pid->kd*(pid->err[0]-pid->err[1]);	
	}
	else
	{
		pid->err[2] = pid->err[1];
		pid->err[1] = pid->err[0];	
		pid->target = set;
		pid->feedback = fdbck;	
		
		if(__fabs(set - fdbck)>__fabs(set+360.0f-fdbck))
			pid->err[0] =set+360.0f-fdbck;
		else
		pid->err[0] = set - fdbck;
		pid->integral+=pid->err[0];
		pid->output =pid->kp*pid->err[0]+pid->ki*pid->integral+pid->kd*(pid->err[0]-pid->err[1]);
	}
//电流限幅
	
	
	if(pid->output>4000)
		pid->output=4000;
	if(pid->output<-4000)
		pid->output=-4000;
	return pid->output;
}



float PID_Cal_Pos(PID *pid_0,PID *pid_1,float fdbck,float set, uint8_t pid_pid_pos_1_flag)
{
	
	
	

	if(__fabs(set-fdbck)>15&&pid_pid_pos_1_flag==1)
	{		
		pid_0->err[2] = pid_0->err[1];
		pid_0->err[1] = pid_0->err[0];			
		pid_0->target = set;
		pid_0->feedback = fdbck;	
		pid_0->err[0] = set - fdbck;
		pid_0->integral+=pid_0->err[0];
		pid_0->output =pid_0->kp*pid_0->err[0]+pid_0->ki*pid_0->integral+pid_0->kd*(pid_0->err[0]-pid_0->err[1]);
		return pid_0->output;
	}
	else
	{		
		pid_1->err[2] = pid_1->err[1];
		pid_1->err[1] = pid_1->err[0];
		pid_1->target = set;
		pid_1->feedback = fdbck;	
		pid_1->err[0] = set - fdbck;
		pid_1->integral+=pid_1->err[0];
		pid_1->output =pid_1->kp*pid_1->err[0]+pid_1->ki*pid_1->integral+pid_1->kd*(pid_1->err[0]-pid_1->err[1]);		
		return pid_1->output;

	}
	
//电流限幅

}

float PID_Cal_Pos1(PID *pid_1,float fdbck,float set)
{
	
	
	
	
		pid_1->err[2] = pid_1->err[1];
		pid_1->err[1] = pid_1->err[0];
		pid_1->target = set;
		pid_1->feedback = fdbck;	
		pid_1->err[0] = set - fdbck;
		pid_1->integral+=pid_1->err[0];
		if(pid_1->integral>1000)
			pid_1->integral=1000;
		else if(pid_1->integral<-1000)
			pid_1->integral=-1000;
		pid_1->output =pid_1->kp*pid_1->err[0]+pid_1->ki*pid_1->integral+pid_1->kd*(pid_1->err[0]-pid_1->err[1]);		
		return pid_1->output;

}

void Current_Limit(float motor_current_output[4])
{         
	for(uint8_t i=0;i<4;i++)
	{
        if (motor_current_output[i] > CURRENT_MAX)                             
            motor_current_output[i] = CURRENT_MAX;                           
        if (motor_current_output[i] < -CURRENT_MAX)                       
            motor_current_output[i] = -CURRENT_MAX;      
	   				
	}				
	
}

void Current_Limit_left(float *motor_current_output)
{         

        if (*motor_current_output > CURRENT_MAX)                             
            *motor_current_output = CURRENT_MAX;                           
        if (*motor_current_output < -CURRENT_MAX)                       
            *motor_current_output = -CURRENT_MAX;      
	   					
	
}
void Speed_Limit_left(float *motor_Speed_output)
{         

        if (*motor_Speed_output > SPEED_LEFT)                             
            *motor_Speed_output = SPEED_LEFT;                           
        if (*motor_Speed_output < -SPEED_LEFT)                       
            *motor_Speed_output = -SPEED_LEFT;      
	   					
	
}

void Speed_Limit(float motor_pos_output[4])
{         
	for(uint8_t i=0;i<4;i++)
	{
        if (motor_pos_output[i] > POS_MAX)
            motor_pos_output[i] = POS_MAX;
         if (motor_pos_output[i] < -POS_MAX)                       
            motor_pos_output[i] = -POS_MAX;   
//        if (motor_pos_output[i] > 0&&motor_pos_output[i] < POS_MIN)                            
//            motor_pos_output[i] = POS_MIN;   
//        if (motor_pos_output[i] < 0&&motor_pos_output[i] > -POS_MIN)                            
//            motor_pos_output[i] = -POS_MIN;  				
     
	}				
	
}



void Speed_Limit1(float motor_pos_output1[4],float motor_pos_output2,float motor_pos_output3,uint8_t id,float yaw)
{	

		if(__fabs(motor_pos_output2 - motor_pos_output3) > 360)
			 POS_MAX = 0.8 * POS_MAX;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 720 && __fabs(motor_pos_output2 - motor_pos_output3) > 600)
//			 POS_MAX = 3000;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 600 && __fabs(motor_pos_output2 - motor_pos_output3) > 480)
//			 POS_MAX = 2400;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 480 && __fabs(motor_pos_output2 - motor_pos_output3) > 360)
//			 POS_MAX = 1800;
		if(__fabs(motor_pos_output2 - motor_pos_output3) < 360 && __fabs(motor_pos_output2 - motor_pos_output3) > 240)
			 POS_MAX = 0.5 * POS_MAX;
		if(__fabs(motor_pos_output2 - motor_pos_output3) < 240 && __fabs(motor_pos_output2 - motor_pos_output3) > 120)
			 POS_MAX = 0.375 * POS_MAX;
		
        if (motor_pos_output1[id] > POS_MAX)
			motor_pos_output1[id] = POS_MAX-yaw;
        if (motor_pos_output1[id] < -POS_MAX)
			motor_pos_output1[id] = -POS_MAX-yaw;
            
	
}



//out_x = Speed_Limit2(out_x, real_x, classis_move.x_set);
//out_y = Speed_Limit2(out_y, real_y, classis_move.y_set);
float Speed_Limit2(float motor_pos_output1,float motor_pos_output2,float motor_pos_output3)
{	

		if(__fabs(motor_pos_output2 - motor_pos_output3) > 360)//
			 POS_MAX = MAX1;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 720 && __fabs(motor_pos_output2 - motor_pos_output3) > 600)
//			 POS_MAX = 3000;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 600 && __fabs(motor_pos_output2 - motor_pos_output3) > 480)
//			 POS_MAX = 2400;
//		if(__fabs(motor_pos_output2 - motor_pos_output3) < 480 && __fabs(motor_pos_output2 - motor_pos_output3) > 360)
//			 POS_MAX = 1800;
		if(__fabs(motor_pos_output2 - motor_pos_output3) < 360 && __fabs(motor_pos_output2 - motor_pos_output3) > 240)
			 POS_MAX = 2200;
		if(__fabs(motor_pos_output2 - motor_pos_output3) < 240 && __fabs(motor_pos_output2 - motor_pos_output3) > 120)
			 POS_MAX = 1500;
		
        if (motor_pos_output1 > POS_MAX)
			return POS_MAX;
        if (motor_pos_output1 < -POS_MAX)
			return  -POS_MAX;
      return  motor_pos_output1;
	
}

   // 初始化S曲线控制器
  //  S_Curve_Init(&x_curve, move_tar.x, x, max_vel, max_acc, max_jerk);


void S_Curve_Init(S_Curve_Controller* ctrl, 
                 float start, float target, 
                 float max_v, float max_a, float max_j)
{
    ctrl->start_pos = start;
    ctrl->target_pos = target;
    ctrl->current_pos = start;
    ctrl->max_vel = max_v;
    ctrl->max_acc = max_a;
    ctrl->max_jerk = max_j;
    ctrl->current_vel = 0;
    ctrl->current_acc = 0;
    ctrl->t = 0;
}

float S_Curve_Update(S_Curve_Controller* ctrl, float dt)
	{
    // 计算剩余距离
    float distance = ctrl->target_pos - ctrl->current_pos;
    float sign = (distance != 0) ? (distance > 0 ? 1.0f : -1.0f) : 0;
    
    // 根据剩余距离调整加速度阶段
    float vel_limit = 0;
    if (__fabs(distance) < (ctrl->current_vel * ctrl->current_vel) / (2 * ctrl->max_acc)) 
			{
				if(sign>0)
				{
        // 进入减速阶段
        vel_limit = ctrl->current_vel - ctrl->max_jerk * dt;
				}
				else if(sign<0)
				{
				vel_limit = ctrl->current_vel +ctrl->max_jerk * dt;
				}
				
      } 
			else 
				{
        // 加速或匀速阶段
        vel_limit = sign*ctrl->max_vel;
        }
    
    // 更新加速度
    if (ctrl->current_vel < vel_limit) {
        ctrl->current_acc += ctrl->max_jerk * dt;
    } else {
        ctrl->current_acc -= ctrl->max_jerk * dt;
    }
    
    // 限制加速度范围
    ctrl->current_acc = fminf(ctrl->max_acc, fmaxf(-ctrl->max_acc, ctrl->current_acc));
    
    // 更新速度
    ctrl->current_vel += ctrl->current_acc * dt;
    ctrl->current_vel = sign * fminf(fabs(ctrl->current_vel), fabs(vel_limit));
    
    // 更新位置
    ctrl->current_pos += ctrl->current_vel * dt;
    ctrl->t += dt;
    
    return ctrl->current_pos;
}
