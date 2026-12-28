#include "stm32f4xx.h"                  // Device header
#include "swith.h"
#include "motion_clock.h"
#include "OLED.h"
#include "LED.h" 

uint8_t qitingflag = 1;
uint8_t start_area;
void Swith_Init(void)
{
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);			//开启GPIOC的时钟
	
	/*GPIO初始化*/
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;					
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;	        //配置PC9
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_Init(GPIOC, &GPIO_InitStructure);							//初始化GPIOC
}

uint8_t swith_out(void)
{   
   return GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_9);
}

uint8_t Swith_GetStartArea(void)
{
    static uint8_t last_raw = 1;
    static uint8_t stable_level = 1;
    static uint32_t change_ms = 0;
    static uint32_t press_ms = 0;
    uint8_t raw = swith_out();
    uint32_t now = MotionClock_Millis();

    if (raw != last_raw)
    {
        last_raw = raw;
        change_ms = now;
    }

    // 按下和松开都需保持 20 ms，滤掉触点抖动
    if (raw == stable_level || (uint32_t)(now - change_ms) < 20U)
        return 0;

    stable_level = raw;
    if (stable_level == 0)  //z
    {
        press_ms = change_ms;
        return 0;
    }

    // 用松开边沿计时，避免把松开消抖的 20 ms 算进按压时间
    return (uint32_t)(change_ms - press_ms) >= 1000U ? 2 : 1;
}

void qitingchoose(void)
{
 uint32_t led_ms = MotionClock_Millis();
     do
     {
         start_area = Swith_GetStartArea();
		     OLED_ShowNum(3, 8,start_area,2);
         if ((uint32_t)(MotionClock_Millis() - led_ms) >= 50U)
         {
             LED_Toggle2();
             led_ms = MotionClock_Millis();
         }
     } while (start_area == 0);
     qitingflag = start_area;

}

