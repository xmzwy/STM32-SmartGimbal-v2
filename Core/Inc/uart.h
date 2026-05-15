/**
 * uart.h - USART1 串口驱动 (寄存器级)
 * PA9=TX, PA10=RX, 115200-8-N-1
 * 不依赖HAL_UART, 节省Flash空间
 */

#ifndef __UART_H
#define __UART_H

#include "stm32f1xx_hal.h"

void MX_USART1_UART_Init(void);
void UART_Printf(const char *fmt, ...);
void UART_SendByte(uint8_t data);

#endif
