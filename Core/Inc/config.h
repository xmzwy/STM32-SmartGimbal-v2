/**
 * config.h - 智能避障与目标追踪舵机云台系统配置
 * STM32F103C8T6
 */

#ifndef __CONFIG_H
#define __CONFIG_H

/* ============ 引脚定义 ============ */

/* SG90舵机 PWM (TIM2_CH1) */
#define SERVO_GPIO_PORT         GPIOA
#define SERVO_GPIO_PIN          GPIO_PIN_3

/* HC-SR04超声波 */
#define TRIG_GPIO_PORT          GPIOB
#define TRIG_GPIO_PIN           GPIO_PIN_0
#define ECHO_GPIO_PORT          GPIOB
#define ECHO_GPIO_PIN           GPIO_PIN_1

/* LED指示灯 */
#define LED_GREEN_GPIO_PORT     GPIOB
#define LED_GREEN_GPIO_PIN      GPIO_PIN_12
#define LED_RED_GPIO_PORT       GPIOB
#define LED_RED_GPIO_PIN        GPIO_PIN_13

/* 蜂鸣器 */
#define BUZZER_GPIO_PORT        GPIOB
#define BUZZER_GPIO_PIN         GPIO_PIN_14

/* 按键 */
#define BTN1_GPIO_PORT          GPIOA
#define BTN1_GPIO_PIN           GPIO_PIN_1   /* 模式切换: FIXED/SCAN */
#define BTN2_GPIO_PORT          GPIOA
#define BTN2_GPIO_PIN           GPIO_PIN_2   /* 子模式切换: AUTO/MANUAL */
#define BTN3_GPIO_PORT          GPIOA
#define BTN3_GPIO_PIN           GPIO_PIN_4   /* 手动角度+ */
#define BTN4_GPIO_PORT          GPIOA
#define BTN4_GPIO_PIN           GPIO_PIN_5   /* 手动角度- */

/* OLED I2C (I2C1) */
#define OLED_I2C_SCL_PORT       GPIOB
#define OLED_I2C_SCL_PIN        GPIO_PIN_6
#define OLED_I2C_SDA_PORT       GPIOB
#define OLED_I2C_SDA_PIN        GPIO_PIN_7

/* ============ 系统参数 ============ */

#define ALARM_DISTANCE_CM       50      /* 报警距离阈值 50cm */
#define DISTANCE_MIN_CM         2       /* 最小有效距离 */
#define DISTANCE_MAX_CM         400     /* 最大有效距离 */
#define DISTANCE_FILTER_SAMPLES 10      /* 滤波采样次数 */
#define DISTANCE_SAMPLE_INTERVAL_MS 50  /* 采样间隔(ms) */

#define SERVO_PERIOD_MS         20      /* PWM周期 20ms (50Hz) */
#define SERVO_MIN_PULSE_US      500     /* 0° 脉宽 500us */
#define SERVO_MAX_PULSE_US      2500    /* 180° 脉宽 2500us */
#define SERVO_DEFAULT_ANGLE     90      /* 默认角度 */
#define SERVO_STEP_DELAY_MS     15      /* 逐度转动延迟 */

#define SCAN_ANGLE_STEP         15      /* 扫描步进角度 */
#define SCAN_PAUSE_MS           200     /* 每个角度停留时间(让舵机稳定) */
#define SCAN_MAX_CYCLE_S        10      /* 扫描周期上限(秒) */

#define OLED_I2C_ADDR           0x78    /* OLED I2C地址 */

#define STATUS_SAFE             0
#define STATUS_DANGER           1

/* ============ 系统模式 ============ */

typedef enum {
    MODE_FIXED = 0,             /* 固定角度模式 */
    MODE_SCAN = 1               /* 扫描模式 */
} SystemMode;

typedef enum {
    SUBMODE_AUTO_AVOID = 0,     /* 智能避障 */
    SUBMODE_MANUAL = 1          /* 手动控制 */
} SubMode;

#endif /* __CONFIG_H */
