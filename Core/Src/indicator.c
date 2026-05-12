/**
 * indicator.c - LED指示灯与蜂鸣器控制实现
 * 安全状态: 绿灯常亮
 * 危险状态: 红灯常亮 + 蜂鸣器间歇响 (1次/秒, 持续0.5秒)
 */

#include "indicator.h"
#include "config.h"

static uint32_t last_toggle_tick = 0;
static uint8_t beep_active = 0;
static uint32_t beep_start_tick = 0;
static uint32_t beep_duration = 0;
static uint8_t current_status = STATUS_SAFE;

void Indicator_Init(void)
{
    Indicator_AllOff();
}

void Indicator_SetSafe(void)
{
    current_status = STATUS_SAFE;
    HAL_GPIO_WritePin(LED_GREEN_GPIO_PORT, LED_GREEN_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LED_RED_GPIO_PORT, LED_RED_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
    beep_active = 0;
}

void Indicator_SetDanger(void)
{
    current_status = STATUS_DANGER;
    HAL_GPIO_WritePin(LED_GREEN_GPIO_PORT, LED_GREEN_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_RED_GPIO_PORT, LED_RED_GPIO_PIN, GPIO_PIN_SET);
}

void Indicator_BeepOnce(uint16_t duration_ms)
{
    beep_active = 1;
    beep_start_tick = HAL_GetTick();
    beep_duration = duration_ms;
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
}

void Indicator_Update(void)
{
    uint32_t now = HAL_GetTick();

    /* 危险状态蜂鸣器控制: 1次/秒, 每次0.5秒 */
    if (current_status == STATUS_DANGER) {
        uint32_t phase = (now % 1000);
        if (phase < 500) {
            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
        }
    }

    /* 单次蜂鸣超时关闭 */
    if (beep_active && (now - beep_start_tick >= beep_duration)) {
        beep_active = 0;
        if (current_status != STATUS_DANGER) {
            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
        }
    }
}

void Indicator_AllOff(void)
{
    HAL_GPIO_WritePin(LED_GREEN_GPIO_PORT, LED_GREEN_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_RED_GPIO_PORT, LED_RED_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}
