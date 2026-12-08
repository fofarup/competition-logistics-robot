#ifndef __DEMO_H__
#define __DEMO_H__

#include "fashion_star_uart_servo.h"

void demo_ping(void);
void demo_setAngle_SingleServo(void);
void demo_setAngle_MultiServo(void);
void demo_setAngle_MultiCircle(void);
void demo_DampingModeAndQueryAngle(void);
void demo_WheelKeepMove(void);
void demo_WheelMoveTime(void);
void demo_WheelMoveCircle(void);
void demo_QueryServoStatus(void);

#endif
