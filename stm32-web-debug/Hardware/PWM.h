#ifndef __PWM_H
#define __PWM_H
#include "stdint.h"  //»√keil»œ ∂uint16_t

void PWM_Init(void);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetCompare3(uint16_t Compare);
void PWM_SetCompare4(uint16_t Compare);


void set_zhuashou_he(void);
void set_zhuashou_kai(void);
/* Preserve the existing servo pulse range in absolute degrees. */
#define YUANTAI_MIN_DEG (-11)
#define YUANTAI_MAX_DEG 360

/* Requested gripper degrees, before servo compensation. */
#define GRIP_MIN_DEG 10
#define GRIP_MAX_DEG 70

void set_yuantai_Angle(float target, float time);
void Yuantai_GetAngles(float *current, float *target);
void Yuantai_Hold(void);
void set_zhuashou_Angle(float target_abs, float speed);
void Wukuaipingtai_Hold(void);
void set_wukuaipingtai_Angle(float target_abs, float speed);
void set_wukuaipingtai_weizhi(int pos);

int move_all(float target_pos, uint16_t speed, uint8_t accel,float target_pos1, uint16_t speed1, uint8_t accel1,float target, float speed_of_yuntai);
void  move_all2(float target_pos, uint16_t speed, float target_pos1,float target);
#endif
