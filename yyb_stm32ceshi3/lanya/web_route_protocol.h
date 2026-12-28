#ifndef __WEB_ROUTE_PROTOCOL_H
#define __WEB_ROUTE_PROTOCOL_H

#include "stm32f4xx_conf.h"

/* LOGI_UART_V1 line protocol used by map-route-planner.html. */
void WebRoute_Init(void);
/* Feed one queued UART5 byte into the line parser from main context. */
void WebRoute_OnByte(uint8_t byte);
/* Exposed for protocol tests; normal firmware feeds it from the UART5 queue. */
void WebRoute_OnLine(char *line);
/* Call continuously from main(). Motor commands are executed here. */
void WebRoute_Poll(void);
/* Start only leg 1 from the on-vehicle button and report OK,START. */
uint8_t WebRoute_StartFromButton(void);
uint8_t WebRoute_IsRunning(void);

#endif
