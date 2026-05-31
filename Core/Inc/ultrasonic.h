/**
 * ultrasonic.h - HC-SR04超声波测距模块驱动
 */

#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f1xx_hal.h"

void Ultrasonic_Init(TIM_HandleTypeDef *htim);
float Ultrasonic_Measure(void);                         /* 触发+等回波, 返回原始距离 */
void Ultrasonic_IC_Callback(TIM_HandleTypeDef *htim);
float Ultrasonic_GetDistance(void);
void Ultrasonic_FlushDistance(void);
uint8_t Ultrasonic_IsDistanceValid(float distance);
float Ultrasonic_GetFilteredDistance(void);
void delay_us(uint32_t us);

#endif /* __ULTRASONIC_H */
