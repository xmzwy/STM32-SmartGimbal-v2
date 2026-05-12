/**
 * button.c - 按键驱动实现（消抖处理）
 * 按键1: 切换固定模式/扫描模式
 * 按键2: 切换智能避障/手动模式
 * 消抖时间: 20ms，响应时间 < 50ms
 */

#include "button.h"

static uint32_t btn1_last_press = 0;
static uint32_t btn2_last_press = 0;
static uint8_t btn1_state = 0;
static uint8_t btn2_state = 0;
static uint8_t btn1_pressed = 0;
static uint8_t btn2_pressed = 0;

#define DEBOUNCE_MS 20
#define COOLDOWN_MS 300

void Button_Init(void)
{
    btn1_last_press = 0;
    btn2_last_press = 0;
    btn1_pressed = 0;
    btn2_pressed = 0;
}

void Button_Scan(void)
{
    uint32_t now = HAL_GetTick();

    /* 按键1: 检测下降沿 */
    uint8_t btn1_raw = (HAL_GPIO_ReadPin(BTN1_GPIO_PORT, BTN1_GPIO_PIN) == GPIO_PIN_RESET);
    if (btn1_raw && btn1_state == 0 && (now - btn1_last_press > COOLDOWN_MS)) {
        HAL_Delay(DEBOUNCE_MS);
        btn1_raw = (HAL_GPIO_ReadPin(BTN1_GPIO_PORT, BTN1_GPIO_PIN) == GPIO_PIN_RESET);
        if (btn1_raw) {
            btn1_pressed = 1;
            btn1_last_press = now;
        }
    }
    btn1_state = btn1_raw;

    /* 按键2: 检测下降沿 */
    uint8_t btn2_raw = (HAL_GPIO_ReadPin(BTN2_GPIO_PORT, BTN2_GPIO_PIN) == GPIO_PIN_RESET);
    if (btn2_raw && btn2_state == 0 && (now - btn2_last_press > COOLDOWN_MS)) {
        HAL_Delay(DEBOUNCE_MS);
        btn2_raw = (HAL_GPIO_ReadPin(BTN2_GPIO_PORT, BTN2_GPIO_PIN) == GPIO_PIN_RESET);
        if (btn2_raw) {
            btn2_pressed = 1;
            btn2_last_press = now;
        }
    }
    btn2_state = btn2_raw;
}

uint8_t Button1_IsPressed(void)
{
    if (btn1_pressed) {
        btn1_pressed = 0;
        return 1;
    }
    return 0;
}

uint8_t Button2_IsPressed(void)
{
    if (btn2_pressed) {
        btn2_pressed = 0;
        return 1;
    }
    return 0;
}
