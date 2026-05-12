/**
 * servo.c - SG90舵机驱动实现
 * PWM频率: 50Hz (周期20ms)
 * 0° = 500us, 90° = 1500us, 180° = 2500us
 * 角度-脉宽公式: pulse_us = 500 + (angle * 2000 / 180)
 *                = 500 + angle * 11.111
 */

#include "servo.h"
#include "config.h"

static TIM_HandleTypeDef *tim_pwm;
static volatile uint8_t current_angle = SERVO_DEFAULT_ANGLE;

void Servo_Init(TIM_HandleTypeDef *htim)
{
    tim_pwm = htim;
    HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
    Servo_SetAngle(SERVO_DEFAULT_ANGLE);
}

void Servo_SetAngle(uint8_t angle)
{
    if (angle > 180) angle = 180;

    uint32_t pulse = 500 + (uint32_t)(angle * 2000UL / 180);
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(tim_pwm);
    uint32_t psc = __HAL_TIM_GET_PRESCALER(tim_pwm);
    uint32_t clk = HAL_RCC_GetPCLK1Freq();
    if (tim_pwm->Instance == TIM1 || tim_pwm->Instance == TIM8)
        clk = HAL_RCC_GetPCLK2Freq();
    uint32_t timer_clk = clk / (psc + 1);
    uint32_t ccr = (pulse * timer_clk) / 1000000UL;

    __HAL_TIM_SET_COMPARE(tim_pwm, TIM_CHANNEL_1, ccr);
    current_angle = angle;
}

void Servo_SmoothMove(uint8_t target_angle)
{
    if (target_angle > 180) target_angle = 180;

    /* 根据角度差计算速度: 5~15°/s */
    int16_t diff = (int16_t)target_angle - (int16_t)current_angle;
    if (diff == 0) return;

    uint16_t step_delay = SERVO_STEP_DELAY_MS;

    if (diff > 0) {
        for (uint8_t a = current_angle; a <= target_angle; a++) {
            Servo_SetAngle(a);
            HAL_Delay(step_delay);
        }
    } else {
        for (uint8_t a = current_angle; a >= target_angle; a--) {
            Servo_SetAngle(a);
            HAL_Delay(step_delay);
        }
    }
}

uint8_t Servo_GetCurrentAngle(void)
{
    return current_angle;
}

/**
 * 180°全景扫描
 * 从0°到180°，以SCAN_ANGLE_STEP步进，每步暂停SCAN_PAUSE_MS
 * 采集中间角度距离数据，然后返回0°
 * 扫描周期控制在SCAN_MAX_CYCLE_S(10秒)以内
 */
void Servo_Scan180(void)
{
    /* 先转到0° */
    Servo_SmoothMove(0);
    HAL_Delay(200);

    /* 0° → 180° */
    for (uint16_t angle = 0; angle <= 180; angle += SCAN_ANGLE_STEP) {
        Servo_SetAngle(angle);
        HAL_Delay(SCAN_PAUSE_MS);
    }

    /* 180° → 0° */
    for (int16_t angle = 180; angle >= 0; angle -= SCAN_ANGLE_STEP) {
        Servo_SetAngle((uint8_t)angle);
        HAL_Delay(SCAN_PAUSE_MS);
    }
}
