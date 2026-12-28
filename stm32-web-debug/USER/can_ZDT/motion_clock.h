#ifndef MOTION_CLOCK_H
#define MOTION_CLOCK_H

#include <stdint.h>


void MotionClock_Init(void); 
uint32_t MotionClock_Millis();  //读当前的定时器的值

	
#endif
