#include "stm32f4xx.h"                  // Device header
#include "yyb_move.h"
#include "OLED.h"
#include "delay.h"
#include <math.h>
#include "swith.h"
#include "wit_c_sdk.h"
#include "PWM.h"
#include <stdio.h>
#include <math.h>
#include "LED.h"
#include "imu.h"
#include "pid.h"
#include "web_debug_config.h"
#if WEB_DEBUG_MODE
extern uint8_t WebDebug_RouteAbort(void);
#endif


#define pi  3.1415926/180
#define PI  3.1415926
float feedbackValue = 0; //这里获取到被控对象的反馈值

PID mypid = {0}; //创建一个PID结构体变量
PID straight_pid = {0};
PID turn_pid = {0};
PID turn1_pid ={0};


/* 按实车反馈采用角度递增方向；仅在段开始锁定目标，跨正负180度不换向。 */
static PID clockwise_pid;
static uint8_t clockwise_target_ready;
static float clockwise_target;

void Car_PID_BeginSegment(void)
{
    clockwise_target_ready = 0U;
}

float Car_PID_ClockwiseError(float target, float yaw, float continuous)
{
    if (!clockwise_target_ready) {
        float delta = fmodf(target - yaw, 360.0f);
        if (delta > 180.0f) delta -= 360.0f;
        if (delta < -180.0f) delta += 360.0f;
        if (fabsf(delta) <= 1.5f) delta = 0.0f;
        else if (delta < 0.0f) delta += 360.0f;
        clockwise_target = continuous + delta;
        /* 沿用原先实际生效的参数，仅改变这两段的方向选择。 */
        clockwise_pid = straight_pid;
        clockwise_pid.error = delta;
        clockwise_pid.lastError = delta;
        clockwise_pid.integral = 0.0f;
        clockwise_pid.output = 0.0f;
        clockwise_target_ready = 1U;
    }
    return clockwise_target - continuous;
}

void PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOut)
{
    pid->kp = p;
    pid->ki = i;
    pid->kd = d;
    pid->maxIntegral = maxI;
    pid->maxOutput = maxOut;
}

void Car_PID_Init(void)
{
    PID_Init(&straight_pid, 1.5f, 0.0005f, 0.5f, 7.0f, 180.0f);
    PID_Init(&turn_pid, 2.0f, 0.00005f,1.0f, 7.0f, 180.0f);
	  PID_Init(&turn1_pid,2.3f,0.0f,1.5f,7.0f,180.0f);
}

/**
  * @brief  进行一次pid计算
  *         参数为(pid结构体,目标值,反馈值)
  *                    
  * @param  pid
  * @param  reference: target_of_value 
  * @param  feedback 
  * @retval None
  */
static void PID_ApplyError(PID *pid)
{
    float dout = (pid->error - pid->lastError) * pid->kd;
    float pout = pid->error * pid->kp;
    pid->integral += pid->error * pid->ki;

    if (pid->integral > pid->maxIntegral) {
        pid->integral = pid->maxIntegral;
    } else if (pid->integral < -pid->maxIntegral) {
        pid->integral = -pid->maxIntegral;
    }

    pid->output = pout + dout + pid->integral;

    if (pid->output > pid->maxOutput) {
        pid->output = pid->maxOutput;
    } else if (pid->output < -pid->maxOutput) {
        pid->output = -pid->maxOutput;
    }
}

void PID_Calc(PID *pid, float reference, float feedback)
{
    float diff = reference - feedback;
    float dout;
    float pout;

    pid->lastError = pid->error;

    if (reference == 270.0f && route == path2way2_m1) {
        // path2way2：90° → 0° → 270°，连续转完
        pid->error = -90.0f - feedback;
    }else if(reference == 270.0f && route == path5way2_m1)
		{
			 pid->error = -90.0f - feedback;
		}else if (reference == 270.0f && route == path5way3_m1) {
        // path2way3：90° → 180° → 270°，连续转完
        if (feedback >= 0.0f) {
            pid->error = 270.0f - feedback;
        } else {
            pid->error = -90.0f - feedback;
        }
    }
		else if (reference == 270.0f && route == path2way3_m1) {
        // path2way3：90° → 180° → 270°，连续转完
        if (feedback >= 0.0f) {
            pid->error = 270.0f - feedback;
        } else {
            pid->error = -90.0f - feedback;
        }
    } else if (diff < -180.0f) {
        pid->error = diff + 360.0f;
    } else if (diff > 180.0f) {
        pid->error = diff - 360.0f;
    } else {
        pid->error = diff;
    }

    dout = (pid->error - pid->lastError) * pid->kd;
    pout = pid->error * pid->kp;
    pid->integral += pid->error * pid->ki;

    if (pid->integral > pid->maxIntegral) {
        pid->integral = pid->maxIntegral;
    } else if (pid->integral < -pid->maxIntegral) {
        pid->integral = -pid->maxIntegral;
    }

    pid->output = pout + dout + pid->integral;

    if (pid->output > pid->maxOutput) {
        pid->output = pid->maxOutput;
    } else if (pid->output < -pid->maxOutput) {
        pid->output = -pid->maxOutput;
    }
}



void car_speed(int vx,int vy,int targetangle, ChassisPidMode mode )  //读取速度  计算航向PID  调用carmove 
{

	float yaw_deg;
	float yaw_continuous;
	float yaw_rate_dps;
	uint32_t sample_sequence;
	
	float theta;
    float cos_theta;
    float sin_theta;
    float body_vx;
    float body_vy;
	
	PID*pid= &straight_pid;
	if(mode==PID_TURN)
	{ PID *pid= &turn_pid;}
	else if(mode==  PID_TURN1)
	{PID*pid =&turn1_pid;}
 // PID *pid = (mode == PID_TURN) ? &turn_pid : &straight_pid;  
	if(imu_get_yaw_sample (&yaw_deg,&yaw_continuous,&yaw_rate_dps,&sample_sequence))
	{
	 feedbackValue =yaw_deg;
		  OLED_ShowSignedNum(3, 1, yaw_deg , 5);
        if (mode == PID_TURN_CW) {
            float error = Car_PID_ClockwiseError((float)targetangle,
                                                 yaw_deg, yaw_continuous);
            pid = &clockwise_pid;
            pid->lastError = pid->error;
            pid->error = error;
            PID_ApplyError(pid);
        } else {
            PID_Calc(pid, targetangle, feedbackValue);
        }
		  theta = yaw_deg * 0.01745329252f;
		    cos_theta = cosf(theta);
        sin_theta = sinf(theta);
		   body_vx =  vx * cos_theta + vy * sin_theta;
       body_vy = -vx * sin_theta + vy * cos_theta;
		 OLED_ShowSignedNum(4, 1, pid->output  , 5);
		car_move((int)body_vx,(int)body_vy,(int)pid->output);
		
  	}
}
		
		
	
	







//float feedbackValue = 0; //这里获取到被控对象的反馈值
//int flagPIDchoose;
//float feedbackValue_pre = 0;
//float targetValue = 0; //这里获取到目标值
//float fAcc[3], fGyro[3], fAngle[3];
//int vx,vy,omiga,flag;
//int vx1,vy1;
//int x2,a2,speedx2,speedy2;
//extern uint32_t delaytime;
//uint32_t delay_time = 0;
//uint32_t real_time = 0;
//uint8_t dianji_move_flag = 0;
//uint8_t PID_control_flag = 0;
//uint8_t circle = 0;
//float same_time = 0;   //测量PID计算中角度坐标的信息是否重复，也即PID计算的内容是否有效

//typedef struct
//{
//   	float kp, ki, kd; //三个系数
//    float error, lastError; //误差、上次误差
//    float integral, maxIntegral; //积分、积分限幅
//    float output, maxOutput; //输出、输出限幅
//}PID;
//PID mypid = {0}; //创建一个PID结构体变量

//void Clear_Init(void);

//void car_movechange(int vx,int vy)
//{
//   vx1=vx;
//	 vy1=vy;
//}

//void PID_Init(PID *pid, float p, float i, float d, float maxI, float maxOut)
//{
//    pid->kp = p;
//    pid->ki = i;
//    pid->kd = d;
//    pid->maxIntegral = maxI;
//    pid->maxOutput = maxOut;
//}
// 

///**
//  * @brief  进行一次pid计算
//  *         参数为(pid结构体,目标值,反馈值)
//  *                    
//  * @param  pid
//  * @param  reference: target_of_value 
//  * @param  feedback 
//  * @retval None
//  */
//void PID_Calc(PID *pid, float reference, float feedback)
//{
// 	//更新数据
//    pid->lastError = pid->error; //将旧error存起来
//    //计算新误差
//    if(reference - feedback < -180){
//		pid->error = reference - feedback + 360; //计算新error
//	}else if(reference - feedback > 180){
//		pid->error = reference - feedback - 360;
//	}else{
//		pid->error = reference - feedback;
//	}	
//    //计算微分
//    float dout = (pid->error - pid->lastError) * pid->kd;
//    //计算比例
//    float pout = pid->error * pid->kp;
//    //计算积分
//    pid->integral += pid->error * pid->ki;
//    //积分限幅
//    if(pid->integral > pid->maxIntegral) pid->integral = pid->maxIntegral;
//    else if(pid->integral < -pid->maxIntegral) pid->integral = -pid->maxIntegral;
//    //计算输出
//    pid->output = pout+dout + pid->integral;
//    //输出限幅
//    if(pid->output > pid->maxOutput) pid->output =   pid->maxOutput;
//    else if(pid->output < -pid->maxOutput) pid->output = -pid->maxOutput;
//}
// 
//void PIDInit(void)
//{

//    PID_Init(&mypid, 1.5, 0.001, 2, 7, 180); //初始化PID参数
//}

//void PID_DIL1(int x,int w,int a,int car_speedx,int car_speedy,uint32_t time,float target)
//{   
//	x2 = x;
//	a2 = a;
//	speedx2 =car_speedx ;
//	speedy2=car_speedy ;
//	omiga = w;
//	delay_time = time;
//	real_time = 0;
//	targetValue = target;
//}
//void PID_DIL(int v_x,int v_y,int w,uint32_t time,float target)
//{   
//	vx = v_x;
//	vy = v_y;
//	omiga = w;
//	delay_time = time;
//	real_time = 0;
//	targetValue = target;
//}


//uint8_t PID_move(int v_x,int v_y,int w,uint32_t time,float target,int pid_choose)
//{   
//	flagPIDchoose=1;
//	TIM_Cmd(TIM4, ENABLE); // 使能TIM4，定时器开始运行
//	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
//	flag = 0; //运动标志位归零
//	change_A(230);//设置PID move 的加速度为 230rpm
//	if(pid_choose == 0){
//		mypid.kp = 2;
//		mypid.ki = 0.0;
//		mypid.kd = 0.8;
//	}else if(pid_choose == 1){
//		mypid.kp = 3.3;
//		mypid.ki = 0.00;		
//		mypid.kd = 1.8;
//		mypid.maxOutput = 30;
//	}else if(pid_choose == 2){  //转动180
//		mypid.kp = 5;
//		mypid.ki = 0.001;
//		mypid.kd = 5;
//	}else if(pid_choose == 3){  //抓夹不伸出去转动90
//		mypid.kp = 2;
//		mypid.ki = 0.05;
//		mypid.kd = 0.4;
//	}else if(pid_choose == 4){  //抓夹伸出去转动90
//		mypid.kp = 2;
//		mypid.ki = 0.07;
//		mypid.kd = 0.4;
//	}
//	if(target > 180){
//		target = target -360;
//	}else if(target < -180){
//		target = target + 360;
//	}
//	PID_DIL(v_x,v_y,w,time,target);
//	while(flag == 0){};flag = 0;
//	mypid.maxOutput = 230;
//	TIM_Cmd(TIM4, DISABLE); 
//	USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
//	delay_ms1(100);//等待定时器完全关闭
//	return 1;
//}

//void PID_move(int x,int w, int a ,int car_speedx,int car_speedy,uint32_t time,int target,int pid_choose) //
//{   
//	mypid.maxOutput = 230;
//	Emm_V5_Reset_CurPos_To_Zero (1);
//	dianji_move_flag = 1;
//		flagPIDchoose =0;
//	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
//	flag = 0; //运动标志位归零
//	if(pid_choose == 0){
//		mypid.kp = 1.5;
//		mypid.ki = 0.1;
//		mypid.kd = 2;
//	}else{
//		mypid.kp = 1.7;
//		mypid.ki = 0.01;
//		mypid.kd = 0.3;
//	}
//	 //uint32_t timeout = 20000;
//	PID_DIL1(x,w,a,car_speedx ,car_speedy,time,target);
//	TIM_Cmd(TIM4, ENABLE); // 使能TIM4，定时器开始运行
//		while(flag == 0){
//		
//		
//		};flag = 0;
//				TIM_Cmd(TIM4, DISABLE); 
//	USART_ITConfig(USART2, USART_IT_RXNE, DISABLE);
//	delay_ms1(100);//等待定时器完全关闭

//}


////定时读取陀螺仪角度数据进行PID计算
//void TIM4_IRQHandler(void)
//{ 
//	if (TIM_GetITStatus(TIM4, TIM_IT_Update) == SET)
//	{   
//		if(real_time <= delay_time && dianji_move_flag){				
//			imu_scan(fAcc, fGyro, fAngle);
//			feedbackValue = fAngle[2]; //反馈值
//			OLED_ShowSignedNum(1, 2,feedbackValue , 5);
//			PID_Calc(&mypid, targetValue, feedbackValue); //进行PID计算，结果在output成员变量
//			if(feedbackValue == feedbackValue_pre){
//				same_time++;
//			}
//			feedbackValue_pre = fAngle[2];						
//			if (flagPIDchoose==1){
//			car_move(vx,vy,mypid.output);}
//			else if(flagPIDchoose==0){
//				OLED_ShowSignedNum(2, 1, (int)mypid.output, 5);   // w，看是不是 NaN/超大
//			PIDcar_move(-x2,mypid.output,a2,speedx2,speedy2);
//			}
//			
//			flag = 0;
//		  }
//		
//		else  {
//			if(flagPIDchoose==0){
//       car_movestop ();
//			delay_ms(delaytime);}  //这个时间可以改变，就可以控制什么时候转，所以这个话要传一个时间
//			else{ car_move(vx1,vy1,0); } //z这个可以改变就可以控制转完弯之后不要停下来而是继续加速
//			flag =1;}
//		real_time+=50; //每次加50ms
//		circle++;
//		TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
//	}
//}
// 

/////*
//	输入横纵移动的坐标，移动移动加速度和速度
//	单位是mm
//	一般设置加速度为70rpm，速度为50rpm
//*/
void car_move_distance(float x,float y,int a_in,int speed_in)
{   
	delay_ms1(10);//防止堵塞can通信
#if WEB_DEBUG_MODE
    if (WebDebug_RouteAbort()) return;
#endif
	change_SNA1(a_in,speed_in);
	car_move_distance_y(x);
	car_move_delay(x,a_in,speed_in,1);
	
	delay_ms1(10);//防止堵塞can通信
#if WEB_DEBUG_MODE
    if (WebDebug_RouteAbort()) return;
#endif
	change_SNA1(a_in,speed_in);
	car_move_distance_x(y);
	car_move_delay(y,a_in,speed_in,0);
}







