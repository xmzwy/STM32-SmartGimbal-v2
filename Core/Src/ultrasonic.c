/**
 * ultrasonic.c - HC-SR04超声波测距模块驱动实现
 * v2.1 ★ 彻底方案: 定时器始终捕获上升沿, 下降沿用 GPIO 轮询
 *     完全消除 CCER 极性切换 — 不再依赖 __HAL_TIM_SET_CAPTUREPOLARITY
 */

#include "ultrasonic.h"
#include "config.h"

static TIM_HandleTypeDef *tim_ic = NULL;

/* 上升沿由 ISR 记录, 下降沿由 GPIO 轮询获取 */
static volatile uint32_t  edge_rising  = 0;
static volatile uint8_t   got_rising   = 0;
static volatile float     current_distance = 0;
static volatile uint8_t   distance_valid   = 0;

/* 滤波缓冲 */
static float   distance_buffer[DISTANCE_FILTER_SAMPLES];
static uint8_t buffer_index = 0;
static uint8_t buffer_full  = 0;

void delay_us(volatile uint32_t us)
{
    uint32_t count = us * 36;
    while (count--) { __NOP(); }
}

void Ultrasonic_Init(TIM_HandleTypeDef *htim)
{
    tim_ic = htim;
    /* 只配一次: 上升沿捕获, 之后永远不改 */
    HAL_TIM_IC_Start_IT(htim, TIM_CHANNEL_4);
    HAL_Delay(100);
    for (int i = 0; i < DISTANCE_FILTER_SAMPLES; i++)
        distance_buffer[i] = 0;
}

/**
 * 发送触发脉冲 + 轮询等待测量完成
 * 返回原始距离(cm), -999.0 = 超时/无效
 */
float Ultrasonic_Measure(void)
{
    /* 关中断防竞态: 确保 got_rising 复位和 TRIG 之间 ISR 不会误触发 */
    __disable_irq();
    got_rising = 0;
    __enable_irq();

    /* 1. 发送触发脉冲 (20us, 部分模块对脉宽敏感) */
    HAL_GPIO_WritePin(TRIG_GPIO_PORT, TRIG_GPIO_PIN, GPIO_PIN_SET);
    delay_us(20);
    HAL_GPIO_WritePin(TRIG_GPIO_PORT, TRIG_GPIO_PIN, GPIO_PIN_RESET);

    /* 2. 等待上升沿 (ISR 置 got_rising) 或超时 */
    uint32_t start = HAL_GetTick();
    while (!got_rising) {
        if (HAL_GetTick() - start >= 50) {
            /* HC-SR04 无响应 (>50ms 超时) */
            current_distance = -999.0f;
            distance_valid = 0;
            return current_distance;
        }
    }

    /* 3. 等待下降沿 (ECHO 变低) 或超时 */
    while (HAL_GPIO_ReadPin(ECHO_GPIO_PORT, ECHO_GPIO_PIN) == GPIO_PIN_SET) {
        if (HAL_GetTick() - start >= 60) {
            current_distance = -999.0f;
            distance_valid = 0;
            got_rising = 0;
            return current_distance;
        }
    }

    /* 4. 下降沿: 读取定时器当前值算脉宽 */
    uint32_t fall_time = tim_ic->Instance->CNT;
    uint32_t pulse;
    if (fall_time > edge_rising)
        pulse = fall_time - edge_rising;
    else
        pulse = (0xFFFF - edge_rising) + fall_time + 1;

    float dist = (float)pulse / 58.0f;
    current_distance = dist;
    distance_valid = (dist >= DISTANCE_MIN_CM && dist <= DISTANCE_MAX_CM);
    got_rising = 0;

    /* 推入滤波缓冲 */
    distance_buffer[buffer_index] = dist;
    buffer_index++;
    if (buffer_index >= DISTANCE_FILTER_SAMPLES) {
        buffer_index = 0;
        buffer_full = 1;
    }

    return current_distance;
}

/**
 * ISR 回调: 只在上升沿触发
 * 定时器始终配置为上升沿捕获, 无需切换极性
 */
void Ultrasonic_IC_Callback(TIM_HandleTypeDef *htim)
{
    if (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_4) return;
    edge_rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4);
    got_rising  = 1;
}

float Ultrasonic_GetDistance(void)
{
    return current_distance;
}

void Ultrasonic_FlushDistance(void)
{
    current_distance = -999.0f;
}

uint8_t Ultrasonic_IsDistanceValid(float distance)
{
    return (distance >= DISTANCE_MIN_CM && distance <= DISTANCE_MAX_CM);
}

float Ultrasonic_GetFilteredDistance(void)
{
    uint8_t count = buffer_full ? DISTANCE_FILTER_SAMPLES : buffer_index;
    if (count == 0) return 0;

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
