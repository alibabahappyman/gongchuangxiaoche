#ifndef __RODESELECT_H
#define __RODESELECT_H
#include  "chassis_control.h"


typedef enum 
{
   PID_STRAIGHT,  //走直线
	 PID_TURN ,	//转弯
	 PID_TURN1,
    PID_TURN_CW  // 连续顺时针转到目标航向（按实车反馈采用角度递增）
}	ChassisPidMode  ;
 
typedef struct   
{
	int vx;  //x的速度
	int vy;  //y的速度
	int targetangle;   //我想要转到的角度
	int t;   //匀速的时间
	int ramp_ms;   //上一段路程过度到这一段路程的过程
  ChassisPidMode pid_mode;
} chassis_PathPoint;  //底盘路劲结构同


extern uint8_t qitingflag;  // 1=启停区1，2=启停区2，由启动按键选择
extern int timeall;  //记录完整路径的总时间
extern chassis_PathPoint *route;//路线选择指针
extern int route_len;//记录整段路线有几段组成
void chassis_startpath(int path,int way);


#endif
