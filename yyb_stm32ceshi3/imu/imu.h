#ifndef __IMU_H
#define __IMU_H

#include "stm32f4xx.h"

void imu_init(void);
void imu_scan(float* fAcc,float* fGyro,float* fAngle);
/* Returns the latest yaw/rate and a counter that changes for every IMU frame. */
uint8_t imu_get_yaw_sample(float *yaw_deg, float *yaw_continuous,float *yaw_rate_dps,
                           uint32_t *sample_sequence);
void Uart2Send(unsigned char *p_data, unsigned int uiSize);
void Usart2Init(unsigned int uiBaud);

#endif
