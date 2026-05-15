/**
 * uart.c - USART1 串口驱动 (寄存器级)
 * PA9=TX, PA10=RX, 115200-8-N-1
 * Baud = 72MHz / (16 * 39.0625) = 115200
 */

#include "uart.h"
#include <stdio.h>
#include <stdarg.h>

void MX_USART1_UART_Init(void)
{
	/* 使能USART1和GPIOA时钟 */
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_IOPAEN;

	/* PA9=TX (AF推挽, 50MHz): CNF=10, MODE=11 → 0xB */
	GPIOA->CRH &= ~(0xF << 4);
	GPIOA->CRH |= (0xB << 4);

	/* PA10=RX (浮空输入): CNF=01, MODE=00 → 0x4 */
	GPIOA->CRH &= ~(0xF << 8);
	GPIOA->CRH |= (0x4 << 8);

	/* 波特率: 72MHz / (16 * 115200) = 39.0625, BRR = 39<<4 | 1 */
	USART1->BRR = (39 << 4) | 1;

	/* 使能USART, TX, RX */
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void UART_SendByte(uint8_t data)
{
	while (!(USART1->SR & USART_SR_TXE));
	USART1->DR = data;
}

void UART_Printf(const char *fmt, ...)
{
	char buf[128];
	va_list ap;
	va_start(ap, fmt);
	int len = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	for (int i = 0; i < len && i < (int)sizeof(buf); i++)
		UART_SendByte((uint8_t)buf[i]);
}
