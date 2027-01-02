#include "stm32f4xx.h"
#include "usart.h"
#include "delay.h"
#include "board.h"
#include "Emm_V5.h"
#include "uart6_ckp.h"
#include "Serial.h"
#include "yyb_move.h"
#include "imu.h"
#include "PWM.h"
#include "LED.h"
#include "OLED.h"
#include "swith.h"
#include "pid.h"
#include "usart5.h"
#include "motion_clock.h"
#include "wit_c_sdk.h"
#include "exti.h"
#include <string.h>
#include <stdarg.h>
#include "chassis_control.h"
#include "web_chassis_motion.h"
#include "rodeselect.h"
#include "route_planning.h"
#include "pathway_select.h"
#include "web_debug_config.h"
#include <stdio.h>
#include <stdlib.h>

//x减物块右移（从外侧往内看）//y+物块往地图内侧走
#define RX_TIMEOUT_MS 15000
#define WEB_ROUTE_BAUD_RATE 115200U
uint32_t systick_ms;
uint32_t delaytime;
uint32_t get_ms(void) //读取保护函数
{
	uint32_t time_val;
	__disable_irq();
	time_val = systick_ms;
	__enable_irq();
	return time_val;
}

char tjcstr[100];
uint32_t  wait_start;
uint8_t select_way[8];
int flag1;
int luxian;
int acc[4];
float direct_x = 0;
float direct_y = 0;
float distance_wukuai = 150;
float x_origin = 0;
float xback;
float yback;
float xbackall;
float ybackall;
float y_origin = 0;
char woshou[9]={0x39,0x38,0x37,0x36,0x35,0x34,0x33,0x32,0x31};
int task[6]; //存储颜色信息(A+B组, 第1次'1'应答前6位)
int p;  //看第一个放置的是多少
int task1[9]; //存储第二次颜色和信息(C+D组, 第2次'1'应答前6位)
int *q=task1;
int wukuaiplace;
uint8_t targetpos;
uint8_t place;//存储物块在云台扇区的位置
int ypcode[6]; //存储第一次颜色位置信息
int ypcode1[6];//存储第二次颜色位置信息
uint8_t obstacleplace(uint8_t message);
float angle = 0;
char wrongnumber[9]={0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30};
char wrongnumber1[9]={0x39,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30};
void wrongnumbercompare(uint8_t message);
void transfer_position_wukuai(uint8_t task_choose);
void qitingchoose(void);
void maduo(uint8_t task,uint8_t number);
void maduochoose(uint8_t nowcolor); //码垛位置选择
void transfer_position_shuzi(uint8_t task_choose);
void fangzhi(uint8_t task , uint8_t number,int p); //色环位置放置物块
void fangzhi_maduo(uint8_t task);  //码垛位置放置物块
void na(uint8_t task,uint8_t number1);   //色环位置拿物块
int woshouceshi(void);   //与jetson实现握手测试
 
void yuanpan(int place);//圆盘位置拿物块
void yuanpan1(uint8_t place);//圆盘位置拿物块，识别就位
void yuanpan2(uint8_t place);//圆盘位置拿物块，识别到物块静止，此时抓取

void sendmessage(uint8_t message);  //
uint8_t uart_wait_packet(void); //等一帧协议包,超时约3秒,返回1=收到,0=超时

char message[] = "Hello, BT - 04 from STM32F407!\r\n";

/* ========================================================================
 * 障碍物登记函数：zhangaiwu(格子1, 格子2, ..., -1)
 * 想放几个障碍就写几个编号，最后一个固定写 -1 表示结束。
 * 例：zhangaiwu(1, 11, -1);     → 障碍在格子 1 和 11
 *     zhangaiwu(1, 7, 12, -1);  → 障碍在格子 1、7、12
 * 格子编号 = 行号×5 + 列号（0~24），固定建筑障碍 {6,8,16,18} 无需写。
 * ======================================================================== */


#if WEB_DEBUG_MODE

#include "segment_defaults.h"
/* Web serial debug mode: UART5 PC12/PD2, 9600 8N1. */
static volatile uint8_t web_rx_head, web_rx_tail, web_stop_requested, web_rx_overflow;
static uint8_t web_rx_ring[128];
static uint8_t web_stop_match;
static char web_line[96];
static uint8_t web_line_len;
static uint32_t web_last_state, web_rx_count;
static long web_pan_current, web_pan_target;
static uint8_t web_pan_sent;
static uint8_t web_vision[9], web_task_bank, web_manual_task;
static char web_reply[256];
static long web_arm_speed, web_arm_accel, web_arm_yaw;
static uint8_t WebDebug_RouteVision(const uint8_t *packet);
static void DecodeMaterialPosition(const uint8_t *packet, uint8_t task_choose);
static void DecodeNumberPosition(const uint8_t *packet, uint8_t task_choose);

/* Called by UART5 IRQ; never performs motor or serial output in interrupt context. */
void WebDebug_RxByte(uint8_t value)
{
    static const char stop_text[] = "DBG,STOP";
    uint8_t next = (uint8_t)((web_rx_head + 1U) & 127U);
    if (next != web_rx_tail) {
        web_rx_ring[web_rx_head] = value;
        web_rx_head = next;
    } else {
        web_rx_overflow = 1U;
    }
    if (value == (uint8_t)stop_text[web_stop_match]) {
        web_stop_match++;
        if (web_stop_match == sizeof(stop_text) - 1U) {
            web_stop_requested = 1U;
            web_stop_match = 0U;
        }
    } else {
        web_stop_match = (value == 'D') ? 1U : 0U;
    }
}

static void WebDebug_PublishImu(void)
{
    static uint32_t last_ms;
    uint32_t now = MotionClock_Millis();
    ImuSample sample;
    char frame[UART5_TELEMETRY_CAPACITY];
    int length;
    float current, target;
    long current_cd, target_cd;

    if ((uint32_t)(now - last_ms) < 250U) return;
    last_ms = now;
    imu_get_sample(&sample);
    length=snprintf(frame, sizeof(frame), "IMU,%lu,%lu,%d,%d,%d,%d,%d,%d\r\n",
                   (unsigned long)sample.angle_sequence, (unsigned long)sample.rate_sequence,
                   sample.angles[0], sample.angles[1], sample.angles[2],
                   sample.rates[0], sample.rates[1], sample.rates[2]);
    Yuantai_GetAngles(&current,&target);
    current_cd=(long)(current*100.0f);
    target_cd=(long)(target*100.0f);
    if (length>0 && (size_t)length<sizeof(frame) &&
        (!web_pan_sent || current_cd!=web_pan_current || target_cd!=web_pan_target)) {
        (void)snprintf(frame+length,sizeof(frame)-(size_t)length,"PAN,%ld,%ld\r\n",current_cd,target_cd);
        if (UART5_TrySendTelemetry(frame)) {
            web_pan_current=current_cd;
            web_pan_target=target_cd;
            web_pan_sent=1U;
        }
    } else UART5_TrySendTelemetry(frame);
}

static uint8_t WebDebug_Abort(void)
{
    if (web_stop_requested) return 1U;
    WebDebug_PublishImu();
    return 0U;
}

static void WebDebug_State(void)
{
    float yaw, rate;
    if (Chassis_ReadYaw(&yaw, &rate)) angle = yaw;
    (void)snprintf(web_reply, sizeof(web_reply),
        "STATE,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%d\r\n",
        (unsigned long)MotionClock_Millis(), (unsigned long)web_rx_count,
        task[0],task[1],task[2],task[3],task[4],task[5],
        task1[0],task1[1],task1[2],task1[3],task1[4],task1[5],
        p,wukuaiplace,(long)(direct_x*100),(long)(direct_y*100),
        (long)(angle*100),(long)(xback*100),(long)(yback*100),
        select_way[0],select_way[1],select_way[2],select_way[3],
        select_way[4],select_way[5],select_way[6],select_way[7],qitingflag);
    UART5_SendString(web_reply);
}

static void WebDebug_Vision(void)
{
    uint8_t i, received, digits = 1U;
    uint32_t interrupt_state = __get_PRIMASK();
    int *bank;
    __disable_irq();
    received = Serial_GetRxFlag();
    if (received) memcpy(web_vision, Serial_RxPacket, sizeof(web_vision));
    __set_PRIMASK(interrupt_state);
    if (!received) return;
    web_rx_count++;
    (void)snprintf(web_reply, sizeof(web_reply),
        "RX,%lu,%02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
        (unsigned long)MotionClock_Millis(),
        web_vision[0],web_vision[1],web_vision[2],web_vision[3],web_vision[4],
        web_vision[5],web_vision[6],web_vision[7],web_vision[8]);
    UART5_SendString(web_reply);
    if (WebDebug_RouteVision(web_vision)) {
        WebDebug_State();
        return;
    }
    for (i = 0U; i < 6U; i++)
        if (web_vision[i] < '0' || web_vision[i] > '9') digits = 0U;
    if (digits && !web_manual_task) {
        bank = web_task_bank ? task1 : task;
        for (i = 0U; i < 6U; i++) bank[i] = web_vision[i] - '0';
        web_task_bank ^= 1U;
        p = bank[3];
    }
    if (web_vision[8] >= '1' && web_vision[8] <= '3')
        wukuaiplace = web_vision[8] - '0';
    WebDebug_State();
}


#include "segment_debug.inc"
#include "route_arm_debug.inc"

static void WebDebug_Command(char *line)
{
    char *end;
    long value;
    uint8_t ok = 0U;
    if (WebDebug_RouteCommand(line)) return;
    if (WebDebug_CameraCommand(line)) return;
    if (strcmp(line, "DBG,HELLO") == 0) {
        web_pan_sent=0U;
        UART5_SendString("OK,HELLO,WEB_DEBUG_V1,UART5,9600,TASK_SET,PROBE,FREEVISION,CAMERA_MOVE,PLATFORM,PAN_ABS19,GRIP10\r\n");
        WebDebug_State();
        WebDebug_SegmentStatus();
        return;
    }
    if (strcmp(line, "DBG,GET") == 0) { WebDebug_State(); return; }
    if ((web_route_mode || web_camera_command) && strcmp(line, "DBG,STOP") != 0) {
        UART5_SendString("ERR,BUSY\r\n");
        return;
    }
    if (strncmp(line, "DBG,TASK,SET,", 13U) == 0) {
        const char *code = line + 13;
        uint8_t i;
        if (web_segment_state == 1U || web_stop_requested) {
            UART5_SendString("ERR,TASK,BUSY\r\n");
            return;
        }
        if (strlen(code) != 15U || code[3] != '+' || code[7] != '+' || code[11] != '+') {
            UART5_SendString("ERR,TASK,FORMAT\r\n");
            return;
        }
        for (i = 0U; i < 3U; i++) {
            if (code[i] < '1' || code[i] > '6' ||
                code[i+4U] < '1' || code[i+4U] > '3' ||
                code[i+8U] < '1' || code[i+8U] > '6' ||
                code[i+12U] < '1' || code[i+12U] > '3') {
                UART5_SendString("ERR,TASK,FORMAT\r\n");
                return;
            }
        }
        for (i = 0U; i < 3U; i++) {
            task[i] = code[i] - '0';
            task[i+3U] = code[i+4U] - '0';
            task1[i] = code[i+8U] - '0';
            task1[i+3U] = code[i+12U] - '0';
        }
        p = task[3];
        web_task_bank = 0U;
        web_manual_task = 1U;
        (void)snprintf(web_reply, sizeof(web_reply), "OK,TASK,SET,%s\r\n", code);
        UART5_SendString(web_reply);
        WebDebug_State();
        return;
    }
    if (WebDebug_SegmentCommand(line)) return;
    if (strncmp(line,"DBG,USART1,SEND,",16)==0) {
        value=strtol(line+16,&end,10);
        if (*end || value<0 || value>255) { UART5_SendString("ERR,USART1,VALUE\r\n"); return; }
        web_probe=0U;
        Serial_SendByte((uint8_t)value);
        (void)snprintf(web_reply,sizeof(web_reply),"TX,USART1,%02lX\r\n",value);
        UART5_SendString(web_reply); return;
    }
    if (strcmp(line, "DBG,STOP") == 0) {
        web_stop_requested = 1U;
        web_camera_command=0U;
        if (web_probe) web_probe=2U;
        Yuantai_Hold();
        Chassis_Stop();
        Emm_V5_Stop_Now(5U,false);
        Emm_V5_Stop_Now(6U,false);
        web_segment_state=4U;
        if (web_route_mode) WebDebug_RouteEnd("STOPPED");
        UART5_SendString("OK,STOP\r\n");
        WebDebug_SegmentStatus();
        web_stop_requested = 0U;
        return;
    }
    if (strcmp(line, "DBG,GRIP,OPEN") == 0) {
        set_zhuashou_kai();
        UART5_SendString("OK,GRIP,OPEN\r\n");
        return;
    }
    if (strcmp(line, "DBG,GRIP,CLOSE") == 0) {
        set_zhuashou_he();
        UART5_SendString("OK,GRIP,CLOSE\r\n");
        return;
    }
    if (strncmp(line, "DBG,CHASSIS,", 12) != 0 &&
        strncmp(line, "DBG,GRIP,ANGLE,", 15) != 0) {
        UART5_SendString("ERR,UNKNOWN_COMMAND\r\n");
        return;
    }
    if (strncmp(line, "DBG,CHASSIS,Y,", 14) == 0) end = line + 14;
    else if (strncmp(line, "DBG,CHASSIS,X,", 14) == 0) end = line + 14;
    else if (strncmp(line, "DBG,CHASSIS,TURN,", 17) == 0) end = line + 17;
    else if (strncmp(line, "DBG,GRIP,ANGLE,", 15) == 0) end = line + 15;
    else { UART5_SendString("ERR,UNKNOWN_COMMAND\r\n"); return; }
    if (*end == '\0') { UART5_SendString("ERR,VALUE\r\n"); return; }
    value = strtol(end, &end, 10);
    if (*end != '\0') { UART5_SendString("ERR,VALUE\r\n"); return; }
    if (strncmp(line, "DBG,GRIP,ANGLE,", 15) == 0) {
        if (value < GRIP_MIN_DEG || value > GRIP_MAX_DEG) { UART5_SendString("ERR,RANGE\r\n"); return; }
        set_zhuashou_Angle((float)value, 350.0f);
        (void)snprintf(web_reply,sizeof(web_reply),"OK,GRIP,ANGLE,%ld\r\n",value);
        UART5_SendString(web_reply);
        return;
    }
    if (value == 0 || value < -300 || value > 300 ||
        (strncmp(line, "DBG,CHASSIS,TURN,",17) == 0 &&
         (value < -180 || value > 180))) {
        UART5_SendString("ERR,RANGE\r\n"); return;
    }
    web_stop_requested = 0U;
    UART5_SendString("OK,EXECUTING\r\n");
    if (strncmp(line, "DBG,CHASSIS,Y,",14) == 0)
        ok = Chassis_MoveAxisEncoderCancelable(1U,(float)value,&CHASSIS_MOTION_DEFAULT,WebDebug_Abort);
    else if (strncmp(line, "DBG,CHASSIS,X,",14) == 0)
        ok = Chassis_MoveAxisEncoderCancelable(0U,(float)value,&CHASSIS_MOTION_DEFAULT,WebDebug_Abort);
    else
        ok = Chassis_TurnRelativeCancelable((float)value,&CHASSIS_TURN_DEFAULT,WebDebug_Abort);
    if (web_stop_requested) { Chassis_Stop(); UART5_SendString("OK,STOP\r\n"); }
    else UART5_SendString(ok ? "OK,MOTION_DONE\r\n" : "ERR,MOTION_FAILED\r\n");
    web_stop_requested = 0U;
    WebDebug_State();
}

static void WebDebug_Poll(void)
{
    uint8_t value;
    WebDebug_Vision();
    if (web_rx_overflow) {
        web_rx_overflow = 0U;
        web_line_len = 0U;
        UART5_SendString("ERR,RX_OVERFLOW\r\n");
    }
    while (web_rx_tail != web_rx_head) {
        value = web_rx_ring[web_rx_tail];
        web_rx_tail = (uint8_t)((web_rx_tail + 1U) & 127U);
        if (value == '\r' || value == '\n') {
            if (web_line_len) {
                web_line[web_line_len] = '\0';
                WebDebug_Command(web_line);
                web_line_len = 0U;
            }
        } else if (web_line_len < sizeof(web_line) - 1U)
            web_line[web_line_len++] = (char)value;
        else {
            web_line_len = 0U;
            UART5_SendString("ERR,LINE_TOO_LONG\r\n");
        }
    }
    WebDebug_SegmentPoll();
    WebDebug_RoutePoll();
    WebDebug_PublishImu();
    if ((uint32_t)(MotionClock_Millis() - web_last_state) >= 250U) {
        web_last_state = MotionClock_Millis();
        WebDebug_State();
    }
}

#endif

int main(void)
{
/*
    所有的中断：
        1.OLED每隔500ms更新角度数据（最好不启用，里面耗时很长）（会影响delay函数的调用正确与否）
        2.delayms1函数在启用时最好关闭所有中断
        3.PID每间隔50ms进行一次PID计算，花25ms给所有电机发送指令（耗时中等）
        4.IMU每次接受信息触发一次中断
        5.视觉给stm32发送信息时触发中断
        6.步进电机到位时发送信息中断
        7.舵机控制每隔20ms定时控制角度
*/
    delay_init(168);
    board_init();  //配置can总线协议
    LED_Init();  //配置LED指示灯
    OLED_Init();   //暂时不启用OLED //OLED中断和TIM5绑定在一起（两个必须同时用）
    Timer6_Init(); //delayms1的时钟
    PWM_Init();      //使用定时器二，开启中断，实时控制舵机角度
    uart5_init(9600);
#if WEB_DEBUG_MODE
    UART5_SendString("OK,UART5_INIT,WEB_DEBUG_V1\r\n");
#endif
    uart6_init(9600);//串口屏用的UART6
    Serial_Init();    //通讯串口1初始化，用UART1(接Jetson视觉)
    Swith_Init();   //开关初始化
    imu_init();  //使用UART2
		MotionClock_Init();
    PID_Init(&mypid, 1.5, 0.001, 2, 7, 180); 
		Car_PID_Init();
    Key_EXTI_Init();//按键中断//向视觉发送重启命令
    Serial_GetRxFlag();
    //清空串口屏
		 NVIC_SetPriority(SysTick_IRQn, NVIC_EncodePriority(NVIC_PriorityGroup_2, 3, 3));
		SysTick_Config(SystemCoreClock / 1000);
    TIM_SetCompare1(TIM3,0);  //关闭补光灯
    WHT101_ANGLEZCali();
#if WEB_DEBUG_MODE
    UART5_SendString("OK,BOOT,WEB_DEBUG_V1\r\n");
    while (1) WebDebug_Poll();
#else
//101z轴置零
	
while(1)
{
//		move_all (-76,1000,220  ,0,1000,240  ,104,13);
//	set_wukuaipingtai_weizhi(0x01);
//	set_zhuashou_he();
//	move_all(-118,1000,220   ,0,2000,240   ,266,13);
//	set_(0x01);
// sendmessage(0x72); 
//	while(woshouceshi()==0)  
//  {
//    LED_Toggle2 ();
//		  delay_ms1 (200);
//	}
//	  qitingchoose(); //通过长按短按确定这个启停区
//		route_planning_init();   // 初始化 25 格地图 + 固定障碍 {6,8,16,18}
//   if(qitingflag ==1 )
//	 {
//		  move_all(0,1000,220   ,0,2000,220,94,13);  //启停区2把94改为-8就可以
//		 sendmessage(0x6B); 
//		 if (obstacleplace(0x6B) == 0) continue;
//	 }
//  else if(qitingflag ==2){
//	 move_all(0,1000,220   ,0,2000,220,-8,13);  //启停区2把94改为-8就可以
//	  sendmessage(0x6C); 
//		if (obstacleplace(0x6C) == 0) continue;
//	}
//  chassis_path(0,select_way[0]);
//	Serial_SendByte(0x31);//第一次发送
//	while(1){
//		if(Serial_GetRxFlag ()==1){
//		task[0]=Serial_RxPacket[0]-0x30;task[1]=Serial_RxPacket[1]-0x30 ;task[2]=Serial_RxPacket[2]-0x30;task[3]=Serial_RxPacket[3]-0x30;
//			task[4]=Serial_RxPacket[4]-0x30;task[5]=Serial_RxPacket[5]-0x30;
//			if(memcmp (wrongnumber ,task,6)==0){
//				Serial_SendByte(0x31);
//				continue;}
//       else 
//			break;
//		}
//	}
//	 Serial_GetRxFlag();
//	 Serial_SendByte(0x31);//第二次发送
//	 while(1){
//		 if(Serial_GetRxFlag()==1){
//			 task1[0]=Serial_RxPacket[0]-0x30;task1[1]=Serial_RxPacket[1]-0x30;task1[2]=Serial_RxPacket[2]-0x30;task1[3]=Serial_RxPacket[3]-0x30;
//			 task1[4]=Serial_RxPacket[4]-0x30;task1[5]=Serial_RxPacket[5]-0x30;
//			 break;}
//}			 
//	 sprintf (tjcstr, "t0.txt=\"%d%d%d+%d%d%d\"",task[0],task[1],task[2],task[3],task[4],task[5]);
//     HMISends(tjcstr);
//     HMISendb (0xff);
//   sprintf (tjcstr, "t1.txt=\"%d%d%d+%d%d%d\"",task1[0],task1[1],task1[2],task1[3],task1[4],task1[5]);
//     HMISends(tjcstr);
//   HMISendb (0xff);  //显示屏上面显示
//  	set_zhuashou_kai();  //抓夹在这里就张开了
//   move_all2(-118,250,0,266);  //边走边把抓夹调整到相对的位置

//			 chassis_path(1,select_way[1]);
//			   wait_start = MotionClock_Millis();
//    while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//		sendmessage(0x78);  
//		wrongnumbercompare(0x78);
//  transfer_position_wukuai(0x01);
// car_move_distance(direct_x,direct_y,100,80);
// wait_start = MotionClock_Millis();
//    while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//		car_move_distance(-direct_x,0,100,80);
//		
//		chassis_path(2,select_way[2]);
//		 sendmessage(0x37); 
//    wrongnumbercompare(0x37);
//    transfer_position_shuzi(0x01);
//   car_move_distance(direct_x,direct_y,100,80);
//  wait_start = MotionClock_Millis();
//    while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//			chassis_path(3,select_way[3]);
//		 sendmessage(0x37); 
//    wrongnumbercompare(0x37);
//    transfer_position_shuzi(0x01);
//		car_move_distance(direct_x,direct_y,100,80);
//		 wait_start = MotionClock_Millis();
//    while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//			chassis_path(4,select_way[4]);
//			sendmessage(0x78); 
//   wrongnumbercompare(0x78);
//	 transfer_position_wukuai(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//	 wait_start = MotionClock_Millis();
//    while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    }
//			car_move_distance(-direct_x,0,100,80);
//		
//		chassis_path(5,select_way[5]);
//		 sendmessage(0x37); 
//    wrongnumbercompare(0x37);
//    transfer_position_shuzi(0x01);
//		car_move_distance(direct_x,direct_y,100,80);
//		 wait_start = MotionClock_Millis();
//		 while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//	
//			chassis_path(6,select_way[6]);
//		sendmessage(0x37); 
//    wrongnumbercompare(0x37);
//    transfer_position_shuzi(0x01);
//		car_move_distance(direct_x,direct_y,100,80);
//		 wait_start = MotionClock_Millis();
//		 while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//    } 
//		
//	move_all2(0,250,0,49.5);  //边走边把抓夹调整到相对的位置
//	chassis_path(7,select_way[7]);
//     wait_start = MotionClock_Millis();
//		 while ((uint32_t)(MotionClock_Millis() - wait_start) < 1000U)
//    {
//			
//    } 									
//move_all(0,1000,220   ,0,2000,240   ,-8,13);


///////////////////////////////////////////////////////////////////////////jetson准备/////////////////////////////////////////////////////////////////////////
sendmessage(0x72); 
while(woshouceshi()==0)  //等待发送握手命令,在命令发送之前这个是在慢闪状态中
  {
    LED_Toggle2 ();
		  delay_ms1 (200);
	}

	  qitingchoose(); //通过长按短按确定这个启停区
		route_planning_init();   // 初始化 25 格地图 + 固定障碍 {6,8,16,18}
   if(qitingflag ==1 )
	 {
		  move_all(0,1000,220   ,0,2000,220,94,13);  //启停区2把94改为-8就可以
		 sendmessage(0x6B); 
		 if (obstacleplace(0x6B) == 0) continue;
	 }
  else if(qitingflag ==2){
	 move_all(0,1000,220   ,0,2000,220,-8,13);  //启停区2把94改为-8就可以
	  sendmessage(0x6C); 
		if (obstacleplace(0x6C) == 0) continue;
	}
//chassis_path(0,select_way[0]);
///////////////////////////////////////////////////////////////////////////第一阶段扫码///////////////////////////////////////////////////////
//	sendmessage(0x31);
//	while(1){
//		if(Serial_GetRxFlag ()==1){
//		task[0]=Serial_RxPacket[0]-0x30;task[1]=Serial_RxPacket[1]-0x30 ;task[2]=Serial_RxPacket[2]-0x30;task[3]=Serial_RxPacket[3]-0x30;
//			task[4]=Serial_RxPacket[4]-0x30;task[5]=Serial_RxPacket[5]-0x30;
//			if(memcmp (wrongnumber ,task,6)==0){
//				sendmessage(0x31);
//				continue;}
//       else 
//			break;
//		}
//	}
//	sendmessage(0x31);//第二次发送
//	 while(1){
//		 if(Serial_GetRxFlag()==1){
//			 task1[0]=Serial_RxPacket[0]-0x30;task1[1]=Serial_RxPacket[1]-0x30;task1[2]=Serial_RxPacket[2]-0x30;task1[3]=Serial_RxPacket[3]-0x30;
//			 task1[4]=Serial_RxPacket[4]-0x30;task1[5]=Serial_RxPacket[5]-0x30;
//			 break;}
//}			 
//	 sprintf (tjcstr, "t0.txt=\"%d%d%d+%d%d%d\"",task[0],task[1],task[2],task[3],task[4],task[5]);
//     HMISends(tjcstr);
//     HMISendb (0xff);
//   sprintf (tjcstr, "t1.txt=\"%d%d%d+%d%d%d\"",task1[0],task1[1],task1[2],task1[3],task1[4],task1[5]);
//     HMISends(tjcstr);
//   HMISendb (0xff);  //显示屏上面显示
//	set_zhuashou_kai();  //抓夹在这里就张开了
//move_all2(-118,250,0,266);  //边走边把抓夹调整到相对的位置
///////////////////////////////////////////////////////////////////////////////取物料////////////////////////////////////////////////////////////////////////
//chassis_path(1,select_way[1]);
// TIM_SetCompare1(TIM3,300);
//  sendmessage(0x78); 
//   wrongnumbercompare(0x78);
//	 transfer_position_wukuai(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//set_zhuashou_kai();
//   sendmessage(0x32); //识别并抓取第一个物料
//    wrongnumbercompare(0x32);
//set_wukuaipingtai_weizhi(0x01);//第1个物块放置的位置
//	 yuanpan(wukuaiplace);
//	 sendmessage(0x33); //识别并抓取第二个物料
//     wrongnumbercompare(0x33);
//set_wukuaipingtai_weizhi(0x02);//第2个物块放置的位置
//	 yuanpan(wukuaiplace);
//	 sendmessage(0x34); //识别并抓取第三个物
//  wrongnumbercompare(0x34);
// set_wukuaipingtai_weizhi(0x03);//第3个物块放置的位置
//	 yuanpan(wukuaiplace);
//	TIM_SetCompare1(TIM3,0);//关闭补光灯
//set_wukuaipingtai_weizhi(0x01);//第1个物块放置的位置
//car_move_distance(-xback,0,100,80);
//move_all2(-76,250,0,113);
//////////////////////////////////////////////////////////////////////粗加工区域放物块////////////////////////////////////////////////////////////////////
//chassis_path(2,select_way[2]);
//p=task[3];
//move_all(-76,1000,220   ,14,2000,240   ,113,13);
//set_zhuashou_he();
//move_all(-76,1000,220   ,0,2000,240   ,113,13);
//move_all(-118,1000,220   ,0,2000,240   ,266,13);
//TIM_SetCompare1(TIM3,300); 
// sendmessage(0x37); 
//  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//	sendmessage(0x37); 
//  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x02);
//	 car_move_distance(direct_x,direct_y,100,80);
//  fangzhi(task[3],1,p); 
//	 fangzhi(task[4],2,p);
//   fangzhi(task[5],3,p);
//   na(task[3],1);
//   na(task[4],2);
//	 na(task[5] ,3);
//TIM_SetCompare1(TIM3,0);
//set_wukuaipingtai_weizhi(0x01);//第1个物块放置的位置
//set_zhuashou_kai();
//move_all2(-76,250,0,113);
//chassis_path(3,select_way[3]);
///////////////////////////////////////////////////////////////////////暂存区放物料//////////////////////////////////////////////////////////
//move_all(-76,1000,220   ,14,2000,240   ,113,13);
//set_zhuashou_he();
//move_all(-76,1000,220   ,0,2000,240   ,113,13);
//move_all(-118,1000,220   ,0,2000,240   ,266,13);
//TIM_SetCompare1(TIM3,300); 
// sendmessage(0x37); 
//	  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//		 sendmessage(0x37); 
//  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x02);
//	 car_move_distance(direct_x,direct_y,100,80);
//   fangzhi(task[3],1,p); 
//	 fangzhi(task[4],2,p);
//   fangzhi(task[5],3,p);
//TIM_SetCompare1(TIM3,0); 
//move_all2(-118,250,0,266);  //边走边把抓夹调整到相对的位置
////////////////////////////////////////////////////////////////////////回到原料区取物料//////////////////////////////////////////////////////
//chassis_path(4,select_way[4]);
//		TIM_SetCompare1(TIM3,300);
//		 sendmessage(0x78); 
//   wrongnumbercompare(0x78);
//	 transfer_position_wukuai(0x01);
//	  set_zhuashou_kai();
//	 car_move_distance(direct_x,direct_y,100,80);
//   sendmessage(0x61); //识别并抓取第一个物料
//     wrongnumbercompare(0x61);
//set_wukuaipingtai_weizhi(0x01);//第1个物块放置的位置
//	 yuanpan(wukuaiplace);
//	 sendmessage(0x62); //识别并抓取第二个物料
//   wrongnumbercompare(0x62);
//set_wukuaipingtai_weizhi(0x02);//第2个物块放置的位置
//	 yuanpan(wukuaiplace);
//	 sendmessage(0x63); //识别并抓取第三个物
//    wrongnumbercompare(0x63);
// set_wukuaipingtai_weizhi(0x03);//第3个物块放置的位置
//	 yuanpan(wukuaiplace);
//	TIM_SetCompare1(TIM3,0);//关闭补光灯
//car_move_distance(-xback,0,100,80);
//set_wukuaipingtai_weizhi(0x01);//第1个物块放置的位置
//move_all2(-76,250,0,113);
///////////////////////////////////////////////////////////第二次到达粗加工区放置物料///////////////////////////////////////////////////
//chassis_path(5,select_way[5]);
//p=task1[3];
//move_all(-76,1000,220   ,14,2000,240   ,113,13);
//set_zhuashou_he();
//move_all(-76,1000,220   ,0,2000,240   ,113,13);
//move_all(-118,1000,220   ,0,2000,240   ,266,13);
//TIM_SetCompare1(TIM3,300); 
// sendmessage(0x37); 
//  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//	sendmessage(0x37); 
//  wrongnumbercompare(0x37);
//	 transfer_position_shuzi(0x02);
//	 car_move_distance(direct_x,direct_y,100,80);
//  fangzhi(task1[3],1,p); 
//	 fangzhi(task1[4],2,p);
//   fangzhi(task1[5],3,p);
//   na(task1[3],1);
//   na(task1[4],2);
//	 na(task1[5] ,3);
//TIM_SetCompare1(TIM3,0);
//move_all2(-118,250,0,266);  //边走边把抓夹调整到相对的位置
//////////////////////////////////////////////////////////////第二次到暂存区进行码垛////////////////////////////////////////////////////////
//chassis_path(6,select_way[6]);
//		sendmessage(0x67);//发命令让视觉拍照识别数字中心位置   
//	wrongnumbercompare (0x67);
//	 transfer_position_shuzi(0x01);
//	 car_move_distance(direct_x,direct_y,100,80);
//	sendmessage(0x67);//发命令让拍照识别数字中心位置  实现第二次定标 
//wrongnumbercompare (0x67);
//	 transfer_position_shuzi(0x02);
//	 car_move_distance(direct_x,direct_y,100,80);
// 	 maduochoose(task1[0]);
//	maduo(task[targetpos] ,1);
//  maduochoose(task1[1]);
//	maduo(task[targetpos] ,2);
//	 maduochoose(task1[2]);
//	 maduo(task[targetpos] ,3);
//move_all2(-118,250,0,266);  //边走边把抓夹调整到相对的位置
//chassis_path(7,select_way[7]);
   }
#endif
}

 void yuanpan(int place)//第一次识别到直接拿
 {
	 
   if(place==1){  //  第一次
   set_zhuashou_kai();
  move_all(-118,1000,220   ,24,2000,240   ,266,13);
	set_zhuashou_he();
	move_all(-118,1000,220   ,0,2000,240   ,266,13);
	move_all (-76,1000,220  ,0,1000,240  ,104,13);
	move_all (-76,1000,220  ,5,1000,240   ,104,13);
  set_zhuashou_kai();
	move_all(-118,1000,220   ,0,2000,240   ,266,13);
		 }
     if(place==2){	 //第二次		 
    move_all(45,1000,220   ,0,2000,240   ,241,13);
  move_all(45,1000,220   ,24,2000,240   ,241,13);
	set_zhuashou_he();
	move_all (-76,1000,220  ,0,1000,240   ,104,13);
	move_all (-76,1000,220  ,5,1000,240   ,104,13);
	set_zhuashou_kai();
	move_all(-118,1000,220   ,0,2000,240   ,266,13);
		 }
	if(place==3)
	{
	 move_all(45,1000,220   ,0,2000,240   ,289,13);
  move_all(45,1000,220   ,24,2000,240   ,289,13);
	 set_zhuashou_he();
	move_all (-76,1000,220  ,0,1000,240   ,104,13);
	move_all (-76,1000,220  ,5,1000,240   ,104,13);
	set_zhuashou_kai();
	move_all (-76,1000,220  ,0,1000,240   ,104,13);
	move_all(-118,1000,220   ,0,2000,240   ,266,13);
	
	}
		 }
    
 
void fangzhi(uint8_t task,uint8_t number,int p )  //第一个是放在哪一个位置上  第二个是从哪一个地方抓
{
	
		if(number==1){
		set_wukuaipingtai_weizhi(0x01);}
		else if (number==2){
		set_wukuaipingtai_weizhi(0x02);}
		else if (number==3){
		set_wukuaipingtai_weizhi(0x03);}
   if(task==1 && p==1){
  move_all (-8,800,80  ,0,2000,240 ,    316,13);//放下的时候慢一点
	 move_all (-8,1000,80  ,107,2000,239   ,316,13);
   set_zhuashou_kai();
  move_all (-8,1000,220  ,0,2000,240  ,316,13);
	 }
	 else if(task==1 && p!=1)
	 {
	 	 set_zhuashou_kai();
  move_all (-76,1000,220  ,0,2000,240   ,104,17);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
  set_zhuashou_he();
  move_all (-76,1000,220  ,0,2000,240   ,104,13);
  move_all (-8,800,80  ,0,2000,240 ,    316,13);//放下的时候慢一点
	 move_all (-8,1000,80  ,107,2000,239   ,316,13);
   set_zhuashou_kai();
  move_all (-8,1000,220  ,0,2000,240  ,316,13);
	 
	 }
	 if(task==2 && p!=2){
		 set_zhuashou_kai();
	move_all (-76,1000,220  ,0,2000,240   ,104,13);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
 set_zhuashou_he();
	move_all (-76,1000,220  ,0,2000,240   ,104,13);
	move_all (-73,1000,220  ,0,2000,240   ,261,13);
	move_all (-73,1000,220  ,107,2000,238   ,261,13);
	set_zhuashou_kai();
	move_all (-73,1000,220  ,0,2000,240   ,261,13);
		 	 }
	 else if (task==2 && p==2)
	 {
	 move_all (-73,1000,220  ,0,2000,240   ,261,13);
	move_all (-73,1000,220  ,107,2000,238   ,261,13);
	set_zhuashou_kai();
	move_all (-73,1000,220  ,0,2000,240   ,261,13);
	 }
	 
	  if(task==3 && p!=3){
			set_zhuashou_kai();
	  move_all (-76,1000,220  ,0,2000,240   ,104,17);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
  set_zhuashou_he();
  move_all (-76,1000,220  ,0,2000,240   ,104,13);
  move_all (-6,800,80  ,0,2000,240 ,    203,13);//放下的时候慢一点
	 move_all (-6,1000,80  ,107,2000,239   ,203,13);
   set_zhuashou_kai();
  move_all (-6,1000,220  ,0,2000,240  ,203,13);
		 	 }
		else if (task==3 && p==3)
		{
		 move_all (-6,800,80  ,0,2000,240 ,    203,13);//放下的时候慢一点
	 move_all (-6,1000,80  ,107,2000,239   ,203,13);
   set_zhuashou_kai();
  move_all (-6,1000,220  ,0,2000,240  ,203,13);
		
		}
		 }

		 
void maduo(uint8_t task,uint8_t number)
{
	if(number==1){
		set_wukuaipingtai_weizhi(0x01);}
		else if (number==2){
		set_wukuaipingtai_weizhi(0x02);}
		else if (number==3){
		set_wukuaipingtai_weizhi(0x03);}
   if(task==1){
 	 set_zhuashou_kai();	 
		 move_all (-76,1000,220  ,0,2000,240   ,104,17);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
  set_zhuashou_he();
  move_all (-76,1000,220  ,0,2000,240   ,104,13);
	move_all (-118,800,80  ,0,2000,240 ,257,13);//放下的时候慢一点
	move_all (-118,800,80  ,0,2000,240 ,316,13);
  move_all (-8,800,80  ,0,2000,240 ,    316,13);//放下的时候慢一点
	 move_all (-8,1000,80  ,48,2000,239   ,316,13);
   set_zhuashou_kai();
  move_all (-8,1000,220  ,0,2000,240  ,316,13);
	 }
	 
	 if(task==2){
		 move_all (-76,1000,220  ,0,2000,240   ,104,13);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
 set_zhuashou_he();
	move_all (-76,1000,220  ,0,2000,240   ,104,13);
	move_all (-73,1000,220  ,0,2000,240   ,261,13);
	move_all (-73,1000,220  ,48,2000,238   ,261,13);
	set_zhuashou_kai();
	move_all (-73,1000,220  ,0,2000,240   ,261,13);

		 	 }
	  if(task==3){
		set_zhuashou_kai();
	move_all (-76,1000,220  ,0,2000,240   ,104,17);
  move_all (-76,1000,220  ,14,2000,240   ,104,13);
  set_zhuashou_he();
  move_all (-76,1000,220  ,0,2000,240   ,104,13);
  move_all (-6,800,80  ,0,2000,240 ,    203,13);//放下的时候慢一点
	move_all (-6,1000,80  ,48,2000,239   ,203,13);
  set_zhuashou_kai();
  move_all (-6,1000,220  ,0,2000,240  ,203,13);
		 	 }
}


void na(uint8_t task,uint8_t number1)
{
	if(number1==1){
		set_wukuaipingtai_weizhi(0x01);}
		else if (number1==2){
		set_wukuaipingtai_weizhi(0x02);}
		else if (number1==3){
		set_wukuaipingtai_weizhi(0x03);}
   if(task==1)
	 {
	 set_zhuashou_kai();
  move_all(-8,1000,220   ,0,2000,240   ,325,13);
  move_all(-8,1000,220   ,110,2000,240   ,325,13);
	set_zhuashou_he();
	move_all (-76,1000,220  ,0,1000,240   ,316,13);
	move_all (-76,1000,220  ,0,1000,240   ,104,13);
	move_all (-76,1000,220  ,14,1000,240   ,104,13);
	set_zhuashou_kai();
	move_all (-76,1000,220  ,0,1000,240  ,104,13);
	 }
		if(task==2)
	 {
	 set_zhuashou_kai();
  move_all(-73,1000,220   ,0,2000,240   ,270,13);
  move_all(-73,1000,220   ,110,2000,240   ,270,13);
	set_zhuashou_he();
	move_all (-76,1000,220  ,0,1000,240 ,261,13);
  move_all (-76,1000,220  ,0,1000,240 ,104,13);
	move_all (-76,1000,220  ,14,1000,240   ,104,13);
	 set_zhuashou_kai();
	 move_all (-76,1000,220  ,0,1000,240   ,104,13);
	 }
	if(task==3)
	 {
	 set_zhuashou_kai();
  move_all(-6,1000,220   ,0,2000,240   ,212,13);
  move_all(-6,1000,220   ,110,2000,240   ,212,13);
	set_zhuashou_he();
	move_all (-76,1000,220  ,0,1000,240   ,203,13);
	move_all (-76,1000,220  ,0,1000,240   ,104,13);
	move_all (-76,1000,220  ,14,1000,240   ,104,13);
	set_zhuashou_kai();
	move_all (-76,1000,220  ,0,1000,240  ,104,13);
	 }

}

int woshouceshi(void)
{
	if(Serial_GetRxFlag()==1)
	{
    char target[]={Serial_RxPacket[0],Serial_RxPacket[1],Serial_RxPacket[2],Serial_RxPacket[3],
			Serial_RxPacket[4],Serial_RxPacket[5],Serial_RxPacket[6],Serial_RxPacket[7],Serial_RxPacket[8]};
		if(memcmp (woshou,target,9)==0)
		{
			return 1;
		}
		else 
			return 0;
	}
	else
		return 0;
}


 void maduochoose(uint8_t nowcolor)
 {
   for(int i=0; i<3;i++)
	 {
	    if(nowcolor==task[i]){
				targetpos =i+3;
				break;
			}
	 }
 }

// task_choose: 0x01 = disk center, 0x02 = material aligned to the claw.
//distance  //为物块的高度
//color //为选择定标到哪一个物块的位置 为0表示任何位置都可以
static void DecodeMaterialPosition(const uint8_t *packet, uint8_t task_choose)
{
	x_origin = (packet[0]-0x30)*1000+(packet[1]-0x30)*100+(packet[2]-0x30)*10+(packet[3]-0x30);
	y_origin = (packet[4]-0x30)*1000+(packet[5]-0x30)*100+(packet[6]-0x30)*10+(packet[7]-0x30);
	float bilichi = 0;
	if(task_choose == 0x01 || task_choose == 0x02){
	bilichi = -0.0035f*68.0f + 1.1967f;
		// Use the claw zone 1 center from vision_modules/claw.py for material.
		x_origin = (task_choose == 0x01 ? 282 : 295)-x_origin;
		y_origin = (task_choose == 0x01 ? 194 : 308)-y_origin;
		direct_x = x_origin * bilichi;   
	direct_y = y_origin * bilichi;
		xback =direct_x;
		yback=direct_y;
	}
}

void transfer_position_wukuai(uint8_t task_choose)
{
    DecodeMaterialPosition(Serial_RxPacket, task_choose);
}

	static void DecodeNumberPosition(const uint8_t *packet, uint8_t task_choose)
	{
	 x_origin = (packet[0]-0x30)*1000+(packet[1]-0x30)*100+(packet[2]-0x30)*10+(packet[3]-0x30);
	y_origin = (packet[4]-0x30)*1000+(packet[5]-0x30)*100+(packet[6]-0x30)*10+(packet[7]-0x30);
	float bilichi = 0;
	if(task_choose == 0x01){  //粗标定
	bilichi = 1.165f;
		x_origin = 283-x_origin ;
		y_origin = 256-y_origin ;
	}else if(task_choose == 0x02){  //细标定
		bilichi =  1.168f;
		x_origin = 283-x_origin;
		y_origin = 256- y_origin;}
		direct_x = x_origin * bilichi;   
	direct_y = y_origin * bilichi;
		xback =direct_x;
		yback=direct_y;
	
	}

void transfer_position_shuzi(uint8_t task_choose)
{
    DecodeNumberPosition(Serial_RxPacket, task_choose);
}

void sendmessage(uint8_t message)
{
	Serial_GetRxFlag();
	Serial_SendByte(message);

}

void wrongnumbercompare(uint8_t message)
{
	uint32_t send_tick=MotionClock_Millis(); 
while(1){	
if(Serial_GetRxFlag()==1){
 char target[]={Serial_RxPacket[0],Serial_RxPacket[1],Serial_RxPacket[2],Serial_RxPacket[3],
			Serial_RxPacket[4],Serial_RxPacket[5],Serial_RxPacket[6],Serial_RxPacket[7],Serial_RxPacket[8]};
		if(memcmp (wrongnumber ,target,9)==0)
		{
			send_tick =systick_ms ;
	   sendmessage(message);
			continue ;
		}
		else {
			wukuaiplace=Serial_RxPacket[8]-0x30;
      break;	}		
  }
  if((uint32_t)(MotionClock_Millis()  -send_tick )>=RX_TIMEOUT_MS )  //超时发送
	{
	  send_tick =MotionClock_Millis() ;
		sendmessage (message );
	}
 }
}


uint8_t obstacleplace(uint8_t message)
{
    int obstacle_id[4];
    int count;
    int i;
	  int j=1;
    int pos;
    uint32_t send_tick = MotionClock_Millis();

    while (1)
    {
        if (Serial_GetRxFlag() == 1)
        {
            uint8_t target[9];

            memcpy(target, Serial_RxPacket, sizeof(target));

            /* 上位机返回无效数据标记，重新请求 */
            if (memcmp(wrongnumber1, target, sizeof(target)) == 0)
            {
                sendmessage(message);
                send_tick = MotionClock_Millis();
                continue;
            }

            /* 检查障碍数量，最多4个 */
            if (target[0] < '0' || target[0] > '4')
            {
                return 0;
            }

            count = target[0] - '0';

            for (i = 0; i < count; i++)
            {
							
                pos = 1 + i * 2;

                /* 检查组成ID的两个字符 */
                if (target[pos] < '0' ||
                    target[pos] > '9' ||
                    target[pos + 1] < '0' ||
                    target[pos + 1] > '9')
                {
                    return 0;
                }

                obstacle_id[i] =
                    (target[pos] - '0') * 10 +
                    (target[pos + 1] - '0');
								OLED_ShowNum(1, j, obstacle_id[i], 2);
								j=j+2;
            }

            /* 更新地图，内部检查ID是否在0～24 */
            if (route_planning_set_obstacles(obstacle_id, count) != 0)
            {
                return 0;
            }

            /* 根据新地图选路 */
            if (pathway_select_plan(select_way) != 0)
            {
                return 0;
            }
      
            return 1;
        }

        /* 使用TIM4时钟判断超时，超时后重新请求 */
        if ((uint32_t)(MotionClock_Millis() - send_tick) >= RX_TIMEOUT_MS)
        {
            sendmessage(message);
            send_tick = MotionClock_Millis();
        }
    }
}
