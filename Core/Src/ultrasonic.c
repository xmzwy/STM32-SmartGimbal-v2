/**
 * ultrasonic.c - HC-SR04超声波测距模块驱动实现
 * 工作流程: MCU发10us+的高电平到Trig → 模块自动发8个40kHz方波
 *         → Echo输出高电平，高电平持续时间 = 超声波往返时间
 * 距离 = (高电平时间 * 340m/s) / 2
 *      = 时间(s) * 17000 cm/s
 *      = 时间(us) * 0.017 cm/us (即 us/58 ≈ cm)
 */

#include "ultrasonic.h"
#include "config.h"

static TIM_HandleTypeDef *tim_echo;
static volatile uint32_t ic_val1 = 0;
static volatile uint32_t ic_val2 = 0;
static volatile uint8_t ic_captured = 0;
static volatile float current_distance = 0;
static volatile uint8_t distance_valid = 0;

/* 滤波缓冲区 */
static float distance_buffer[DISTANCE_FILTER_SAMPLES];
static uint8_t buffer_index = 0;
static uint8_t buffer_full = 0;

void Ultrasonic_Init(TIM_HandleTypeDef *htim)
{
    tim_echo = htim;
    HAL_TIM_IC_Start_IT(htim, TIM_CHANNEL_4);
    /* 启动后让模块稳定 */
    HAL_Delay(100);
    for (int i = 0; i < DISTANCE_FILTER_SAMPLES; i++)
        distance_buffer[i] = 0;
}

void Ultrasonic_Trigger(void)
{
    HAL_GPIO_WritePin(TRIG_GPIO_PORT, TRIG_GPIO_PIN, GPIO_PIN_SET);
    delay_us(15);
    HAL_GPIO_WritePin(TRIG_GPIO_PORT, TRIG_GPIO_PIN, GPIO_PIN_RESET);
}

void delay_us(uint32_t us)
{
    /* 简单软件延迟，用于触发脉冲 (72MHz下约72周期/us) */
    uint32_t count = us * 36;
    while (count--) { __NOP(); }
}

void Ultrasonic_IC_Callback(TIM_HandleTypeDef *htim)
{
    if (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4) {
        if (ic_captured == 0) {
            ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_FALLING);
            ic_captured = 1;
        } else {
            ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_RISING);
            ic_captured = 0;

            /* 计算脉冲宽度 */
            uint32_t pulse;
            if (ic_val2 > ic_val1)
                pulse = ic_val2 - ic_val1;
            else
                pulse = (0xFFFF - ic_val1) + ic_val2 + 1;

            /* 距离(cm) = 脉宽(us) / 58 (1us ≈ 0.017cm, 即 1cm ≈ 58us) */
            float dist = (float)pulse / 58.0f;

            if ((dist >= DISTANCE_MIN_CM) && (dist <= DISTANCE_MAX_CM)) {
                distance_valid = 1;
            } else {
                distance_valid = 0;
            }

            /* 滑动滤波 */
            distance_buffer[buffer_index] = dist;
            buffer_index++;
            if (buffer_index >= DISTANCE_FILTER_SAMPLES) {
                buffer_index = 0;
                buffer_full = 1;
            }
        }
    }
}

float Ultrasonic_GetDistance(void)
{
    return current_distance;
}

uint8_t Ultrasonic_IsDistanceValid(float distance)
{
    return (distance >= DISTANCE_MIN_CM && distance <= DISTANCE_MAX_CM);
}

float Ultrasonic_GetFilteredDistance(void)
{
    uint8_t count = buffer_full ? DISTANCE_FILTER_SAMPLES : buffer_index;
    if (count == 0) return 0;

    /* 排序取中位值，去掉最大和最小各2个 */
    float sorted[DISTANCE_FILTER_SAMPLES];
    for (int i = 0; i < count; i++)
        sorted[i] = distance_buffer[i];

    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (sorted[i] > sorted[j]) {
                float tmp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = tmp;
            }
        }
    }

    uint8_t trim = count / 5;
    if (trim < 1) trim = 1;
    float sum = 0;
    for (int i = trim; i < count - trim; i++)
        sum += sorted[i];

    current_distance = sum / (count - 2 * trim);
    return current_distance;
}
