#ifndef __USART5_H
#define __USART5_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

void uart5_init(u32 bound);
void UART5_SendString(char *str);
void UART5_SendArray(uint8_t *data, uint16_t len);
/* Debug telemetry is queued in main context and sent by the UART5 interrupt. */
#define UART5_TELEMETRY_CAPACITY 96U
uint8_t UART5_TrySendTelemetry(const char *frame);
void fasong_task_code(void);

#endif
