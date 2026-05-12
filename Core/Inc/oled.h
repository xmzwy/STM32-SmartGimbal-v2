/**
 * oled.h - 0.96寸OLED SSD1306 I2C驱动
 */

#ifndef __OLED_H
#define __OLED_H

#include "stm32f1xx_hal.h"

#define OLED_WIDTH  128
#define OLED_HEIGHT 64

void OLED_Init(I2C_HandleTypeDef *hi2c);
void OLED_Clear(void);
void OLED_Display(void);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t intLen, uint8_t decLen, uint8_t size);
void OLED_Printf(uint8_t x, uint8_t y, const char *fmt, ...);
void OLED_ClearLine(uint8_t y, uint8_t size);

#endif /* __OLED_H */
