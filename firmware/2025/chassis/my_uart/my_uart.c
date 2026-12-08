#include "my_uart.h"
#include "mytask.h"

/**
 * @brief �������������������ļ����ã���Ҫ�ⲿ����
 */
float pos_x=0,last_pos_x=0;
float pos_y=0,last_pos_y=0;
float zangle=0,last_zangle=0;
float xangle=0;
float yangle=0;
float w_z=0;
extern uint8_t uart_flag;
 extern float smoothed_x, smoothed_y,total_x, total_y;




/**
 * @brief 发送更新航向角指令
 * @param angle 要设置的航向角值（Z轴角度）
 */




void stract(char strdestination[],char strsource[],int num)
{
		int i=0,j=0;
	  while(strdestination[i]!='\0')i++;
	
	  for(j=0;j<num;j++)strdestination[i++]=strsource[j];
}


void update_x(float new_x)
{
  int i=0;
	char update_x[8]="ACTX";
		
	static union 
	{
	  float X;
		char data[4];
	}new_set;
	
	new_set.X=new_x;
	stract(update_x,new_set.data,4);
	
	for(i=0;i<8;i++)
	{
	   HAL_UART_Transmit(&huart1, (uint8_t *)update_x[i],1, 100);
	}
 osDelay(10); 
	//total_x      = 0;    smoothed_x   = 0;

}

void update_y(float new_x)
{
  int i=0;
	char update_x[8]="ACTY";
		
	static union 
	{
	  float X;
		char data[4];
	}new_set;
	
	new_set.X=new_x;
	stract(update_x,new_set.data,4);
	
	for(i=0;i<8;i++)
	{
	   HAL_UART_Transmit(&huart1, (uint8_t *)update_x[i],1, 100);
	}
	 osDelay(10); 
   
    //total_y      = 0;    smoothed_y   = 0;
}
void update_Z(float new_x)
{
  int i=0;
	char update_x[8]="ACTJ";
		
	static union 
	{
	  float X;
		char data[4];
	}new_set;
	
	new_set.X=new_x;
	stract(update_x,new_set.data,4);
	
	for(i=0;i<8;i++)
	{
	   HAL_UART_Transmit(&huart1, (uint8_t *)update_x[i],1, 100);
	}
 osDelay(10); 
}
void reset(void)
{
  int i=0;
	char update[4]="ACT0";
	
	for(i=0;i<4;i++)
	{
	   HAL_UART_Transmit(&huart1, (uint8_t *)update[i],1, 100);
	}
 osDelay(10); 
}
/**
 * @brief ���ݽ�������  �����MCUƽ̨����������⣬ֻ�轫���ڽ��յ���ֵ����ú������ɽ���
 * @param  rec ���ڽ��յ����ֽ�����
 */
void Data_Analyse(uint8_t rec)
{
	static uint8_t ch;
	static union
	{
		uint8_t date[24];
		float ActVal[6];
	}posture;
	static uint8_t count=0;
	static uint8_t i=0;

	ch=rec;
	switch(count)
	{
		case 0:
			if(ch==0x0d)
				count++;
			else
				count=0;
			break;
		case 1:
			if(ch==0x0a)
			{
				i=0;
				count++;
			}
			else if(ch==0x0d);
			else
				count=0;
			break;
		case 2:
			posture.date[i]=ch;
			i++;
			if(i>=24)
			{
				i=0;
				count++;
			}
			break;
		case 3:
			if(ch==0x0a)
				count++;
			else
				count=0;
			break;
		case 4:
			if(ch==0x0d)
			{
				zangle=posture.ActVal[0];
				xangle=posture.ActVal[1];
				yangle=posture.ActVal[2];
				pos_x=posture.ActVal[3];
				pos_y=posture.ActVal[4];
				w_z=posture.ActVal[5];
			}
			count=0;
			break;
		default:
			count=0;
		break;
	}
}
