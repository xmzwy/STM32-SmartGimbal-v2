/**
 * oled.c - 0.96寸OLED SSD1306 I2C驱动实现
 * 分辨率: 128x64, I2C地址: 0x3C (0x78<<1)
 */

#include "oled.h"
#include "oledfont.h"
#include "config.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

static I2C_HandleTypeDef *oled_i2c;
static uint8_t oled_buffer[128 * 64 / 8];  /* 128*64/8 = 1024 bytes */

/* SSD1306命令 */
#define OLED_CMD     0x00
#define OLED_DATA    0x40

static void OLED_WriteCmd(uint8_t cmd)
{
    uint8_t buf[2] = {OLED_CMD, cmd};
    HAL_I2C_Master_Transmit(oled_i2c, OLED_I2C_ADDR, buf, 2, 10);
}

static void OLED_WriteData(uint8_t data)
{
    uint8_t buf[2] = {OLED_DATA, data};
    HAL_I2C_Master_Transmit(oled_i2c, OLED_I2C_ADDR, buf, 2, 10);
}

void OLED_Init(I2C_HandleTypeDef *hi2c)
{
    oled_i2c = hi2c;

    HAL_Delay(100);

    OLED_WriteCmd(0xAE); /* display off */
    OLED_WriteCmd(0x20); /* Set Memory Addressing Mode */
    OLED_WriteCmd(0x00); /* Horizontal Addressing Mode */
    OLED_WriteCmd(0xB0); /* Set Page Start Address for Page Addressing Mode,0-7 */
    OLED_WriteCmd(0xC8); /* Set COM Output Scan Direction */
    OLED_WriteCmd(0x00); /* low column address */
    OLED_WriteCmd(0x10); /* high column address */
    OLED_WriteCmd(0x40); /* start line address */
    OLED_WriteCmd(0x81); /* set contrast control register */
    OLED_WriteCmd(0xFF);
    OLED_WriteCmd(0xA1); /* set segment re-map 0 to 127 */
    OLED_WriteCmd(0xA6); /* set normal display */
    OLED_WriteCmd(0xA8); /* set multiplex ratio(1 to 64) */
    OLED_WriteCmd(0x3F); /* 1/64 duty */
    OLED_WriteCmd(0xA4); /* Entire Display ON */
    OLED_WriteCmd(0xD3); /* set display offset */
    OLED_WriteCmd(0x00); /* not offset */
    OLED_WriteCmd(0xD5); /* set display clock divide ratio/oscillator frequency */
    OLED_WriteCmd(0xF0); /* set divide ratio */
    OLED_WriteCmd(0xD9); /* set pre-charge period */
    OLED_WriteCmd(0x22);
    OLED_WriteCmd(0xDA); /* set com pins hardware configuration */
    OLED_WriteCmd(0x12);
    OLED_WriteCmd(0xDB); /* set vcomh */
    OLED_WriteCmd(0x20);
    OLED_WriteCmd(0x8D); /* set DC-DC enable */
    OLED_WriteCmd(0x14);
    OLED_WriteCmd(0xAF); /* display ON */

    OLED_Clear();
    OLED_Display();
}

void OLED_Clear(void)
{
    memset(oled_buffer, 0x00, sizeof(oled_buffer));
}

void OLED_Display(void)
{
    for (uint8_t i = 0; i < 8; i++) {
        OLED_WriteCmd(0xB0 + i); /* set page address */
        OLED_WriteCmd(0x00);     /* set low column address */
        OLED_WriteCmd(0x10);     /* set high column address */

        uint8_t buf[129];
        buf[0] = OLED_DATA;
        memcpy(buf + 1, &oled_buffer[i * OLED_WIDTH], OLED_WIDTH);
        HAL_I2C_Master_Transmit(oled_i2c, OLED_I2C_ADDR, buf, OLED_WIDTH + 1, 100);
    }
}

/* 在指定位置画点 */
static void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;
    uint8_t page = y / 8;
    uint8_t bit = y % 8;
    if (t)
        oled_buffer[page * OLED_WIDTH + x] |= (1 << bit);
    else
        oled_buffer[page * OLED_WIDTH + x] &= ~(1 << bit);
}

/* 显示6x8字符 */
static void OLED_ShowChar6x8(uint8_t x, uint8_t y, char ch)
{
    if (ch < ' ' || ch > 'z') ch = ' ';
    uint8_t idx = ch - ' ';
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t data = Font6x8[idx][i];
        for (uint8_t j = 0; j < 8; j++) {
            OLED_DrawPoint(x + i, y + j, (data >> j) & 0x01);
        }
    }
}

/* 显示8x16字符 */
static void OLED_ShowChar8x16(uint8_t x, uint8_t y, char ch)
{
    if (ch < ' ' || ch > 'z') ch = ' ';
    uint8_t idx = ch - ' ';
    for (uint8_t i = 0; i < 8; i++) {
        uint8_t data_up = Font8x16[idx][i];
        uint8_t data_down = Font8x16[idx][i + 8];
        for (uint8_t j = 0; j < 8; j++) {
            OLED_DrawPoint(x + i, y + j, (data_up >> j) & 0x01);
            OLED_DrawPoint(x + i, y + j + 8, (data_down >> j) & 0x01);
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size)
{
    while (*str) {
        if (size == 8)
            OLED_ShowChar6x8(x, y, *str);
        else if (size == 16)
            OLED_ShowChar8x16(x, y, *str);
        x += size / 2;
        if (x + size / 2 >= OLED_WIDTH) {
            x = 0;
            y += size;
        }
        str++;
    }
}

static uint32_t ipow10(uint8_t n)
{
    uint32_t r = 1;
    while (n--) r *= 10;
    return r;
}

void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    uint8_t temp;
    for (uint8_t i = 0; i < len; i++) {
        temp = (num / ipow10(len - i - 1)) % 10;
        if (size == 8)
            OLED_ShowChar6x8(x + (size / 2) * i, y, '0' + temp);
        else
            OLED_ShowChar8x16(x + (size / 2) * i, y, '0' + temp);
    }
}

void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t intLen, uint8_t decLen, uint8_t size)
{
    uint32_t intPart = (uint32_t)num;
    OLED_ShowNum(x, y, intPart, intLen, size);
    if (size == 8)
        OLED_ShowChar6x8(x + (size / 2) * intLen, y, '.');
    else
        OLED_ShowChar8x16(x + (size / 2) * intLen, y, '.');

    uint32_t decPart = (uint32_t)((num - intPart) * (float)ipow10(decLen));
    if (size == 8)
        OLED_ShowNum(x + (size / 2) * (intLen + 1), y, decPart, decLen, size);
    else
        OLED_ShowNum(x + (size / 2) * (intLen + 1), y, decPart, decLen, size);
}

void OLED_Printf(uint8_t x, uint8_t y, const char *fmt, ...)
{
    char buf[32];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    OLED_ShowString(x, y, buf, 8);
}

void OLED_ClearLine(uint8_t y, uint8_t size)
{
    for (uint8_t i = 0; i < OLED_WIDTH; i++) {
        for (uint8_t j = 0; j < size; j++) {
            OLED_DrawPoint(i, y + j, 0);
        }
    }
}
