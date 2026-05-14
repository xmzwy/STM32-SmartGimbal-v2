#ifndef __BUTTON_H
#define __BUTTON_H

#include "stm32f1xx_hal.h"
#include "config.h"

void Button_Init(void);
void Button_Scan(void);
uint8_t Button1_IsPressed(void);
uint8_t Button2_IsPressed(void);
uint8_t Button3_IsPressed(void);
uint8_t Button4_IsPressed(void);

#endif
