#include "stm32f4xx.h"

#ifndef __SWITH_H
#define __SWITH_H

extern  uint8_t qitingflag;
void Swith_Init(void);
uint8_t swith_out(void);
/* 需先初始化 MotionClock；0=等待，1=短按，2=长按，松开后返回。 */
uint8_t Swith_GetStartArea(void);
void qitingchoose(void);


#endif
