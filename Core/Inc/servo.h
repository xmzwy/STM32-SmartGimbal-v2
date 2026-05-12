/**
 * servo.h - SG90舵机驱动
 */

#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f1xx_hal.h"

void Servo_Init(TIM_HandleTypeDef *htim);
void Servo_SetAngle(uint8_t angle);
void Servo_SmoothMove(uint8_t target_angle);
uint8_t Servo_GetCurrentAngle(void);
void Servo_Scan180(void);

#endif /* __SERVO_H */
