#ifndef _MY_UART_
#define _MY_UART_

#include "stdio.h"	
#include "stdint.h"
#include "usart.h"
#include "main.h"

extern float pos_x,last_pos_x;
extern float pos_y,last_pos_y;
extern float zangle,last_zangle;


void Send_Reset_Command(void);
void Encoder_Reset(void);
void Data_Analyse(uint8_t rec);
void Send_Update_Angle_Command(float angle);
void Send_Update_X_Command(float position_x);
void Send_Update_Y_Command(float position_y);

void update_x(float new_x);
void stract(char strdestination[],char strsource[],int num);
void update_Z(float new_x);
void update_y(float new_x);
void reset(void);


#endif


