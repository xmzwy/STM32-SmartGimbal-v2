/**
 * main.h - 主程序头文件
 */

#ifndef __MAIN_H
#define __MAIN_H

#include "stm32f1xx_hal.h"
#include "config.h"
#include "ultrasonic.h"
#include "servo.h"
#include "oled.h"
#include "indicator.h"
#include "button.h"
#include "uart.h"

void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_TIM2_Init(void);
void MX_TIM3_Init(void);
void MX_I2C1_Init(void);

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern I2C_HandleTypeDef hi2c1;

#endif /* __MAIN_H */
