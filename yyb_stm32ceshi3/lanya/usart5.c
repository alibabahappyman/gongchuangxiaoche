#include "usart5.h"
#include "hmi.h"
#include "LED.h"
#include "Serial.h"
#include "swith.h"
#include "LED.h"
#include "delay.h"
#include <string.h>

static u8 RxCounter1=0;
static u8 RxBuffer1[10];
static u8 RxState1 = 0;	
static u8 RxFlag1 = 0;
u16 USART5_RX_STA=0;
int i;
char test[10];

#define WEB_DEBUG_LINE_MAX 85U
static uint8_t web_command_active = 0U;
static uint8_t web_command_length = 0U;
static char web_command[WEB_DEBUG_LINE_MAX + 1U];

void uart5_init(u32 bound)
{  	 
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);	 //根据芯片情况选择端口
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE); //使能UART5时钟
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
	
	GPIO_PinAFConfig(GPIOC, GPIO_PinSource12, GPIO_AF_UART5);	
	GPIO_PinAFConfig(GPIOD, GPIO_PinSource2, GPIO_AF_UART5);	 

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_OType=GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_PuPd=GPIO_PuPd_UP;
	GPIO_Init(GPIOC, &GPIO_InitStructure); 

	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_Init(GPIOD, &GPIO_InitStructure); 

	//USART NVIC配置
	NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;	
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);	
	
	//USART 初始化设置
	USART_InitStructure.USART_BaudRate = bound;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
	USART_Init(UART5, &USART_InitStructure);      
	
	USART_ITConfig(UART5, USART_IT_RXNE, ENABLE); 
	USART_Cmd(UART5, ENABLE);                     
}

/**
  ******************************************************************************
  * @brief  UART5中断服务程序（接收帧格式数据处理）
  * @note   接收帧格式为：0x04（起始字节1）+ 0x05（起始字节2）+ 数据（6字节）+ 0x06（结束字节）
  *         共9个字节，其中第1、2字节为帧头，第9字节为帧尾。
  *         当接收完整帧后，设置RxFlag1为1，用户可在主程序中读取RxBuffer1处理数据。
  * @param  无
  * @retval 无
  ******************************************************************************
  */
static void WebDebug_ProcessCommand(char *line)
{
    static const char send_prefix[] = "DBG,USART1,SEND,";
    unsigned int value = 0U;
    const char *cursor;
    char reply[40];

    if (strcmp(line, "DBG,HELLO") == 0)
    {
        UART5_SendString("OK,HELLO,WEB_DEBUG_V1,UART5,9600\r\n");
        return;
    }

    if (strncmp(line, send_prefix, sizeof(send_prefix) - 1U) == 0)
    {
        cursor = line + sizeof(send_prefix) - 1U;
        if (*cursor == '\0')
        {
            UART5_SendString("ERR,USART1,VALUE\r\n");
            return;
        }

        while (*cursor >= '0' && *cursor <= '9')
        {
            value = value * 10U + (unsigned int)(*cursor - '0');
            if (value > 255U)
            {
                UART5_SendString("ERR,USART1,VALUE\r\n");
                return;
            }
            cursor++;
        }

        if (*cursor != '\0')
        {
            UART5_SendString("ERR,USART1,VALUE\r\n");
            return;
        }

        Serial_SendByte((uint8_t)value);
        (void)snprintf(reply, sizeof(reply), "TX,USART1,%02X\r\n", value);
        UART5_SendString(reply);
    }
}

void UART5_IRQHandler(void)
{
    if (USART_GetITStatus(UART5, USART_IT_RXNE) != RESET)
    {
        uint8_t r = (uint8_t)USART_ReceiveData(UART5);

        if (web_command_active != 0U)
        {
            if (r == '\n')
            {
                web_command[web_command_length] = '\0';
                WebDebug_ProcessCommand(web_command);
                web_command_active = 0U;
                web_command_length = 0U;
            }
            else if (r != '\r')
            {
                if (web_command_length < WEB_DEBUG_LINE_MAX)
                {
                    web_command[web_command_length++] = (char)r;
                }
                else
                {
                    web_command_active = 0U;
                    web_command_length = 0U;
                    UART5_SendString("ERR,UART5,LINE_TOO_LONG\r\n");
                }
            }
            return;
        }

        if (r == 'D' && RxState1 == 0)
        {
            web_command_active = 1U;
            web_command_length = 0U;
            web_command[web_command_length++] = (char)r;
            return;
        }

        if ((USART5_RX_STA & 0x8000) == 0)
        {
            if (RxState1 == 0 && r == 0x04)
            {
                RxState1 = 1;
                RxBuffer1[RxCounter1++] = r;
            }
            else if (RxState1 == 1 && r == 0x05)
            {
                RxState1 = 2;
                RxBuffer1[RxCounter1++] = r;
            }
            else if (RxState1 == 2)
            {
                RxBuffer1[RxCounter1++] = r;
                if (RxCounter1 >= 9)
                {
                    RxState1 = 3;
                    RxFlag1 = 1;
                }
            }
            else if (RxState1 == 3)
            {
                if (RxBuffer1[RxCounter1 - 1] == 0x06)
                {
                    USART_ITConfig(UART5, USART_IT_RXNE, DISABLE);
                    if (RxFlag1)
                    {
                        UART5_SendArray(RxBuffer1, 6);
                    }
                    RxFlag1 = 0;
                    RxCounter1 = 0;
                    RxState1 = 0;
                    USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);
                }
            }
            else
            {
                RxState1 = 0;
                RxCounter1 = 0;
                for (i = 0; i < 9; i++)
                {
                    RxBuffer1[i] = 0x00;
                }
            }
        }
        else
        {
            RxState1 = 0;
            RxCounter1 = 0;
            for (i = 0; i < 9; i++)
            {
                RxBuffer1[i] = 0x00;
            }
        }
    }
}


void UART5_SendString(char *str) 
{
	while (*str != '\0') {
		while (USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET);
		USART_SendData(UART5, (uint8_t)*str);
		str++;
	}
}

void UART5_SendArray(uint8_t *data, uint16_t len)
{
    uint16_t i;
    for(i = 0; i < len; i++)
    {
        // 等待发送缓冲区为空
        while (USART_GetFlagStatus(UART5, USART_FLAG_TXE) == RESET);
        // 发送一个字节
        USART_SendData(UART5, data[i]);
    }
    // 等待所有数据发送完成
    while (USART_GetFlagStatus(UART5, USART_FLAG_TC) == RESET);
}

void find_congji()
{
	UART5_SendString("AT+NAME=STM32_Master\r\n");//设置蓝牙模块名称
	delay_ms(1000);
	// 搜索设备 
	UART5_SendString("AT+PSWD=1234\r\n");//两个要对应的pin值
	delay_ms(1000);
	UART5_SendString("AT+ROLE=1\r\n");//设置为主机模式（主动连接别人，不能被主动连接）
	delay_ms(1000);	
	UART5_SendString("AT+BIND=98:DA:20:07:6D:F5\r\n");//写上从机的蓝牙地址
}


void fasong_task_code(void)
{
	Serial_SendByte(0x72);
	uint8_t task_code[7];
//	task_code[0] = RxBuffer1[2];
//	task_code[1] = RxBuffer1[3];
//	task_code[2] = RxBuffer1[4];
//	task_code[3] = 0x2B;
//	task_code[4] = RxBuffer1[5];
//	task_code[5] = RxBuffer1[6];
//	task_code[6] = RxBuffer1[7];
	delay_ms1(500);
//	while(swith_out() == 1){		
//		LED_Toggle2();
//		delay_ms1(50);
//	}
	task_code[0] = 0x31;
	task_code[1] = 0x32;
	task_code[2] = 0x33;
	task_code[3] = 0x2B;
	task_code[4] = 0x33;
	task_code[5] = 0x32;
	task_code[6] = 0x31;
	Serial_SendArray(task_code,7);
}
