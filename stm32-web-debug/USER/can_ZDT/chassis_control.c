#include "stm32f4xx.h"          
#include "chassis_control.h"
#include "rodeselect.h"
#include "motion_clock.h"
#include "pid.h"
#include "yyb_move.h"
#include "OLED.h"
#include "imu.h"
#include <math.h>
#include "web_debug_config.h"
#if WEB_DEBUG_MODE
extern uint8_t WebDebug_RouteAbort(void);
#endif

#define CHASSIS_CONTROL_PERIOD_MS 10U
int point_num;
void point_judge(int startime,int nowtime );
void chassis_pid_reset(void );

ChassisStatus chassis_status = CHASSIS_IDLE;
ChassisStatus Chassis_GetStatus(void)
{
    return chassis_status;
}


uint8_t Chassis_IsBusy(void)  //判断当前底盘的状态
{
    return chassis_status == CHASSIS_RUNNING;
}

void path_speed(int n,uint32_t elapsed) //n;正在执行第几段  elapsed;这一段已经执行了多少毫秒
{
     chassis_PathPoint *p = &route[n];

    float vx = p->vx;
    float vy = p->vy;

    float next_vx;
    float next_vy;
    float u;
    float s;

	if(elapsed >= (uint32_t)p->t && p->ramp_ms>0)
	{
	  if(n+1<route_len)
		{
		  next_vx = route[n+1].vx ;
			next_vy =route[n+1].vy ;
		}
		else 
		{
		  next_vx=0;
			next_vy=0;
		}
  u=(float)(elapsed -(uint32_t)p->t)/(float)p->ramp_ms;
		
		if(u>1.0f)
			u=1.0f;
		
		s=u*u*(3.0f-2.0f*u);
		
		vx=p->vx +(next_vx-p->vx)*s;
		vy=p->vy +(next_vy - p->vy )*s;
	}
	
  car_speed((int)vx,(int)vy,p->targetangle ,p->pid_mode );
	
}
    
	uint8_t turn_wait_ready(chassis_PathPoint *p)  //保证车身转正再进行速度过度
	{
	  uint32_t begin =MotionClock_Millis ();
		uint32_t last_control =begin - CHASSIS_CONTROL_PERIOD_MS;
		
		uint32_t stable_start =0;
		uint32_t last_sample=begin ;
		uint32_t last_sep=0;
		uint32_t sep;
		uint32_t now;
		
		uint8_t stable=0;
		
		float yaw;
		float rate;
		float continuous;
		float error;
		
		(void)imu_get_yaw_sample (&yaw ,&continuous ,&rate,&last_sep);
		
		while(1)
		{
#if WEB_DEBUG_MODE
            if (WebDebug_RouteAbort()) { car_movestop(); return 0; }
#endif
		 now =MotionClock_Millis();
			if((uint32_t )(now-begin )>=1500U)
				return 0;
			if((uint32_t)(now-last_sample )>200U)
				stable =0;
			if((uint32_t)(now -last_control )< CHASSIS_CONTROL_PERIOD_MS)
				continue ;
			last_control =now;
			car_speed(p->vx,p->vy ,p->targetangle,p->pid_mode);
			if(!imu_get_yaw_sample (&yaw,&continuous ,&rate,&sep))
			{
			  stable = 0;
				continue ;
			}
			if(sep==last_sep)
				continue ;
			last_sep =sep;
			now=MotionClock_Millis();
			if((uint32_t)(now-begin )>=1500U)
				return 0;
			if((uint32_t)(now-last_sample)>200U)
				stable =0;
			last_sample =now;
			
            if (p->pid_mode == PID_TURN_CW) {
                error = Car_PID_ClockwiseError((float)p->targetangle,
                                               yaw, continuous);
            } else {
			error = (float)p->targetangle -yaw;
			while(error >180.0f)
				error -=360.0f;
			while(error<-180.0f)
				error+=360.0f;
            }
			
		if(fabsf(error)<=1.5f && fabsf(rate)<=5.0f )  //如果老是在转弯那里速度太慢就把这个宽限放宽一点就可以  一个变成3  一个变成10
		{
		 if(!stable )
		 {
		   stable=1;
			 stable_start=now;
		 }
		 if((uint32_t)(now -stable_start)>=100U)
		 return 1;
		}
		 else
		 {
			 stable =0;
		 }
		}
	}
	

uint8_t chassis_path(int path,int way)
{
	uint32_t  startime;
	uint32_t elapsed;//当前这一段已经执行了多久
	uint32_t duration;//当前这一段一共需要执行多久
	uint32_t  nowtime;
	uint32_t  lastcontroltime;
	uint8_t turn_checked;
	timeall=0;

  chassis_startpath(path,way);
  if (route == 0 || route_len <= 0) { car_movestop(); chassis_status=CHASSIS_FAULT; return 0; } 	//选择出是哪一个路径  并且计算这个路径段
  chassis_pid_reset();
  chassis_status=CHASSIS_RUNNING;  //显示这个正在走动
	lastcontroltime = MotionClock_Millis()- CHASSIS_CONTROL_PERIOD_MS;
	
	for(point_num =0;point_num<route_len;point_num++)
	{
    turn_checked=0;
    Car_PID_BeginSegment();
	 startime=MotionClock_Millis();
		duration=(uint32_t)route [point_num].t +(uint32_t)route[point_num].ramp_ms;
		while(1)
		{
#if WEB_DEBUG_MODE
          if (WebDebug_RouteAbort()) { car_movestop(); chassis_status=CHASSIS_FAULT; return 0; }
#endif
		  nowtime=MotionClock_Millis ();
			elapsed =(uint32_t)(nowtime - startime );
			if((route[point_num].pid_mode == PID_TURN || route[point_num].pid_mode ==PID_TURN1 || route[point_num].pid_mode == PID_TURN_CW) && !turn_checked && elapsed >= (uint32_t)route[point_num].t)
			{
			  if(!turn_wait_ready(&route[point_num]))
				{
#if WEB_DEBUG_MODE
                  car_movestop(); chassis_status=CHASSIS_FAULT; return 0;
#endif
				  OLED_ShowString(1,1,"TURN TIMEOUT"); //如果判断失败就直接运行下一段路径
				}
				  turn_checked = 1;
				  nowtime = MotionClock_Millis();
          startime = nowtime - (uint32_t)route[point_num].t;
				
				  lastcontroltime =  nowtime -  CHASSIS_CONTROL_PERIOD_MS;
				  continue;
			}
			
			if(elapsed >=duration)
				break ;
			if((uint32_t )(nowtime -lastcontroltime )>= CHASSIS_CONTROL_PERIOD_MS)
			{
			  lastcontroltime =nowtime ;
				path_speed(point_num,elapsed);
			OLED_ShowSignedNum(2, 1,(int)route[point_num].targetangle , 5);
			
			}
		
		}
		
	}
	car_movestop ();
	chassis_status = CHASSIS_DONE ;
	return 1;
	}

	
void chassis_pid_reset(void )
{
    straight_pid.error = 0.0f;
    straight_pid.lastError = 0.0f;
    straight_pid.integral = 0.0f;
    straight_pid.output = 0.0f;

    turn_pid.error = 0.0f;
    turn_pid.lastError = 0.0f;
    turn_pid.integral = 0.0f;
    turn_pid.output = 0.0f;
	
	  turn1_pid.error = 0.0f;
    turn1_pid.lastError = 0.0f;
    turn1_pid.integral = 0.0f;
    turn1_pid.output = 0.0f;

	 
}