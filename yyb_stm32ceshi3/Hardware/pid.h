#ifndef __PID_H
#define __PID_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h"
#include "LED.h"
#include "Emm_V5.h"
#include "rodeselect.h"

extern chassis_PathPoint path2way2_m1[];
extern chassis_PathPoint path2way3_m1[];
extern chassis_PathPoint path5way2_m1[];
extern chassis_PathPoint path5way3_m1[];

typedef struct
{
   	float kp, ki, kd; //三个系数
    float error, lastError; //误差、上次误差
    float integral, maxIntegral; //积分、积分限幅
    float output, maxOutput; //输出、输出限幅
}PID;
  extern   PID mypid;
  extern   PID straight_pid;
  extern   PID turn_pid;
  extern   PID turn1_pid;


void car_speed(int vx,int vy,int targetangle, ChassisPidMode mode );
void Car_PID_Init(void);
void Car_PID_BeginSegment(void);
float Car_PID_ClockwiseError(float target, float yaw, float continuous);
extern uint32_t delaytime;
void car_movechange(int vx,int vy);
extern int flag;
extern PID mypid;
extern uint8_t PID_control_flag;
extern float fAcc[3], fGyro[3], fAngle[3];
void PID_DIL(int v_x,int v_y,int w,uint32_t time,float target);

uint8_t PID_move(int v_x,int v_y,int w,uint32_t time,float target,int pid_choose);
void PID_move1(int x,int w, int a ,int car_speedx,int car_speedy,uint32_t time,int target,int pid_choose);
//单位是mm
void car_move_distance(float x,float y,int a_in,int speed_in);
void PID_car_move_distance(float x,float y,float angel,float speed);
void PID_Init(PID *pid, float p, float i,
              float d, float maxI, float maxOut);
#endif
