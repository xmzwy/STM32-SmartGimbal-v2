/**
 * indicator.h - LED指示灯与蜂鸣器控制
 */

#ifndef __INDICATOR_H
#define __INDICATOR_H

#include "stm32f1xx_hal.h"

void Indicator_Init(void);
void Indicator_SetSafe(void);
void Indicator_SetDanger(void);
void Indicator_BeepOnce(uint16_t duration_ms);
void Indicator_Update(void);
void Indicator_AllOff(void);

#endif /* __INDICATOR_H */
