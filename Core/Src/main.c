/**
 * main.c - 智能避障与目标追踪舵机云台系统 主程序
 * 硬件平台: STM32F103C8T6
 * 功能: 超声波测距 + SG90舵机控制 + OLED显示 + 蜂鸣器报警
 *      固定角度模式 / 180°扫描模式 / 智能避障 / 手动控制
 */

#include "main.h"
#include <stdio.h>
#include <stdlib.h>

/* 外设句柄 */
TIM_HandleTypeDef htim2;  /* 舵机PWM */
TIM_HandleTypeDef htim3;  /* 超声波输入捕获 */
I2C_HandleTypeDef hi2c1;  /* OLED I2C */

/* 系统状态 */
static volatile SystemMode sys_mode = MODE_FIXED;
static volatile SubMode    sub_mode  = SUBMODE_AUTO_AVOID;
static volatile uint8_t    system_status = STATUS_SAFE;

/* 扫描数据 */
#define SCAN_POINTS (180 / SCAN_ANGLE_STEP + 1)  /* 37 points */
static float scan_distances[SCAN_POINTS];
static uint8_t scan_count = 0;

/* 超声波原始数据 */
static volatile float ultrasonic_raw = 0;
static volatile uint8_t ultrasonic_updated = 0;

/* 定时更新标记 */
static uint32_t last_display_update = 0;
static uint32_t last_distance_update = 0;
static uint32_t last_indicator_update = 0;

/* 函数声明 */
static void System_Init(void);
static void FixedAngle_Mode(void);
static void Update_OLED(void);
static void Check_Buttons(void);
static void Find_Safe_Angle(float *safe_angle);

/* ==================== 外设初始化 ==================== */

void SystemClock_Config(void)
{
    /* 使用HSE 8MHz外部晶振, PLL倍频到72MHz
     * 在CubeMX生成的代码基础上简化
     */
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; /* 8MHz * 9 = 72MHz */
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;  /* APB1: 36MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;  /* APB2: 72MHz */
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
    HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq() / 1000);
}

void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* LED & Buzzer */
    GPIO_InitStruct.Pin = LED_GREEN_GPIO_PIN | LED_RED_GPIO_PIN | BUZZER_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Servo PWM pin */
    GPIO_InitStruct.Pin = SERVO_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* Ultrasonic Trig */
    GPIO_InitStruct.Pin = TRIG_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Ultrasonic Echo */
    GPIO_InitStruct.Pin = ECHO_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* Buttons */
    GPIO_InitStruct.Pin = BTN1_GPIO_PIN | BTN2_GPIO_PIN | BTN3_GPIO_PIN | BTN4_GPIO_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* OLED I2C */
    GPIO_InitStruct.Pin = OLED_I2C_SCL_PIN | OLED_I2C_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void MX_TIM2_Init(void)
{
    /* TIM2: 舵机PWM, 50Hz, PA0 (TIM2_CH1) */
    TIM_OC_InitTypeDef sConfigOC = {0};

    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 72 - 1;        /* 72MHz / 72 = 1MHz (1us) */
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 20000 - 1;        /* 20ms周期 (50Hz) */
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim2);

    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 1500;               /* 初始: 90° (1500us) */
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4);
}

void MX_TIM3_Init(void)
{
    /* TIM3: 超声波输入捕获, PB1 (TIM3_CH4) */
    TIM_IC_InitTypeDef sConfigIC = {0};

    __HAL_RCC_TIM3_CLK_ENABLE();

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 72 - 1;        /* 1MHz (1us) */
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 65535;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_IC_Init(&htim3);

	HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(TIM3_IRQn);
    sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
    sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
    sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
    sConfigIC.ICFilter = 0;
    HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_4);
}

void MX_I2C1_Init(void)
{
    /* I2C1: OLED通信, PB6(SCL) PB7(SDA) */
    __HAL_RCC_I2C1_CLK_ENABLE();

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;       /* 400kHz fast mode */
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

/* ==================== 主程序 ==================== */

static void System_Init(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();

    Servo_Init(&htim2);
    Ultrasonic_Init(&htim3);
    OLED_Init(&hi2c1);
    Indicator_Init();
    Button_Init();

    Indicator_SetSafe();

    /* 启动屏幕 */
    OLED_ShowString(0, 0, " Intelligent", 16);
    OLED_ShowString(0, 16, " Gimbal Sys", 16);
    OLED_ShowString(0, 36, " Initializing...", 8);
    OLED_Display();
    HAL_Delay(1500);
    OLED_Clear();
    OLED_Display();

    UART_Printf("\r\n=== STM32 SmartGimbal v1.1 ===\r\n");
    UART_Printf("USART1 115200-8N1 ready\r\n\r\n");
}

static uint8_t scan_in_progress = 0;
static uint8_t safe_angle_found = 0;
static uint8_t tracking_angle = SERVO_DEFAULT_ANGLE;
static uint8_t danger_count = 0;

/* 连续扫描状态 (扩展功能1) */
static int16_t cs_angle = 0;
static int8_t  cs_dir = 1;
static uint8_t cs_need_init = 1;

/* 检查按键并切换模式 */
static void Check_Buttons(void)
{
    Button_Scan();

    /* 按键1: 切换FIXED/SCAN */
    if (Button1_IsPressed()) {
        if (sys_mode == MODE_FIXED) {
            sys_mode = MODE_SCAN;
            scan_in_progress = 0;
            safe_angle_found = 0;
            cs_need_init = 1;
        } else {
            sys_mode = MODE_FIXED;
            sub_mode = SUBMODE_AUTO_AVOID;
            safe_angle_found = 0;
        }
        Indicator_BeepOnce(100);
        OLED_ClearLine(48, 16);
        OLED_Printf(0, 52, "%s/%s",
            sys_mode == MODE_FIXED ? "FIXED" : "SCAN",
            sub_mode == SUBMODE_AUTO_AVOID ? "AUTO" : "MANL");
        OLED_Display();
        HAL_Delay(300);
    }

    /* 按键2: 切换AUTO_AVOID/MANUAL */
    if (Button2_IsPressed()) {
        if (sub_mode == SUBMODE_AUTO_AVOID)
            sub_mode = SUBMODE_MANUAL;
        else
            sub_mode = SUBMODE_AUTO_AVOID;

        if (sys_mode == MODE_SCAN && sub_mode == SUBMODE_MANUAL)
            cs_need_init = 1;

        Indicator_BeepOnce(100);
        OLED_ClearLine(48, 16);
        OLED_Printf(0, 52, "%s/%s",
            sys_mode == MODE_FIXED ? "FIXED" : "SCAN",
            sub_mode == SUBMODE_AUTO_AVOID ? "AUTO" : "MANL");
        OLED_Display();
        HAL_Delay(300);
    }
}

/* 手动控制: 按键3/4调整角度 */
static void Manual_Mode(void)
{
    static uint8_t manual_angle = SERVO_DEFAULT_ANGLE;

    if (Button3_IsPressed()) {
        if (manual_angle < 180) manual_angle += 5;
        Servo_SetAngle(manual_angle);
    }
    if (Button4_IsPressed()) {
        if (manual_angle >= 5) manual_angle -= 5;
        Servo_SetAngle(manual_angle);
    }

    /* 测距+报警 */
    Ultrasonic_Trigger();
    HAL_Delay(60);
    float dist = Ultrasonic_GetFilteredDistance();
    if (dist > 0 && dist <= ALARM_DISTANCE_CM) {
        Indicator_SetDanger();
    } else if (dist > ALARM_DISTANCE_CM) {
        Indicator_SetSafe();
    }
}

/* 固定角度模式 (默认90°前视) */
static void FixedAngle_Mode(void)
{
    /* 舵机转到默认角度 */
    Servo_SetAngle(SERVO_DEFAULT_ANGLE);

    /* 触发测距 */
    Ultrasonic_Trigger();
    HAL_Delay(60); /* 等待超声波回波 */
    float dist = Ultrasonic_GetFilteredDistance();

    if (dist <= 0) {
        /* 无有效数据, 保持当前状态 */
        return;
    }

    /* 状态判断 */
    if (dist > ALARM_DISTANCE_CM) {
        if (system_status != STATUS_SAFE) {
            system_status = STATUS_SAFE;
            Indicator_SetSafe();
        }
    } else {
        if (system_status != STATUS_DANGER) {
            system_status = STATUS_DANGER;
            Indicator_SetDanger();
        }
    }
}

/* 连续扫描模式 (扩展功能1: 0°→180°→0° 往复扫描, 周期≤10s) */
static void ContinuousScan_Step(void)
{
	if (cs_need_init) {
		cs_angle = 0;
		cs_dir = 1;
		cs_need_init = 0;
	}

	Servo_SetAngle((uint8_t)cs_angle);
	HAL_Delay(15);

	Ultrasonic_Trigger();
	HAL_Delay(60);
	float dist = Ultrasonic_GetDistance();

	/* 记录距离 */
	uint8_t idx = (uint8_t)cs_angle / SCAN_ANGLE_STEP;
	if (idx < SCAN_POINTS) scan_distances[idx] = dist;

	/* 报警 */
	if (dist > 0 && dist <= ALARM_DISTANCE_CM) {
		system_status = STATUS_DANGER;
		Indicator_SetDanger();
		HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
		HAL_Delay(80);
		HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
	} else if (dist > ALARM_DISTANCE_CM) {
		system_status = STATUS_SAFE;
		Indicator_SetSafe();
	}

	/* OLED实时更新 */
	OLED_ClearLine(32, 8);
	OLED_Printf(0, 32, "CScan:%3d D:%.0f", (int)cs_angle, dist);
	OLED_Display();

	/* 串口输出到上位机 */
	UART_Printf("ANGLE:%3d DIST:%.1f cm [%s]\r\n", (int)cs_angle, dist,
		dist > 0 && dist <= ALARM_DISTANCE_CM ? "DANGER" :
		dist > ALARM_DISTANCE_CM ? "SAFE" : "INVALID");

	/* 移动到下一角度 */
	cs_angle += cs_dir * SCAN_ANGLE_STEP;
	if (cs_angle >= 180) { cs_angle = 180; cs_dir = -1; }
	else if (cs_angle <= 0) { cs_angle = 0; cs_dir = 1; }
}

/* 查找最安全的角度: 选距离>50cm中最远的, 否则取所有方向中最远的 */
static void Find_Safe_Angle(float *safe_angle)
{
    float best_safe = 0, best_any = 0;
    int16_t safe_idx = -1, any_idx = -1;

    for (uint8_t i = 0; i < SCAN_POINTS; i++) {
        float d = scan_distances[i];
        if (d > best_any) { best_any = d; any_idx = i; }
        if (d > ALARM_DISTANCE_CM && d > best_safe) {
            best_safe = d; safe_idx = i;
        }
    }

    if (safe_idx >= 0)
        *safe_angle = (float)(safe_idx * SCAN_ANGLE_STEP);
    else if (any_idx >= 0)
        *safe_angle = (float)(any_idx * SCAN_ANGLE_STEP);
    else
        *safe_angle = SERVO_DEFAULT_ANGLE;
}

/* OLED显示更新 */
static void Update_OLED(void)
{
    uint8_t angle = Servo_GetCurrentAngle();
    float dist = Ultrasonic_GetFilteredDistance();

    /* 逐行清除, 避免全屏闪烁 */
    OLED_ClearLine(0, 16);
    OLED_Printf(0, 0, "Angle: %3d", angle);
    OLED_Printf(64, 0, "T:%3d", tracking_angle);

    OLED_ClearLine(16, 8);
    if (dist >= 2 && dist <= 400)
        OLED_Printf(0, 16, "Dist: %5.1f cm", dist);
    else
        OLED_Printf(0, 16, "Dist: ---.- cm");

    OLED_ClearLine(32, 8);
    if (sys_mode == MODE_SCAN && sub_mode == SUBMODE_MANUAL) {
        /* 连续扫描: 显示实时扫描数据 */
        OLED_Printf(0, 32, "CScan:%3d D:%.0f", (int)cs_angle,
            Ultrasonic_GetDistance());
    } else {
        OLED_Printf(0, 32, "%s %s",
            system_status == STATUS_SAFE ? "SAFE" : "DANGER",
            sys_mode == MODE_SCAN ? (safe_angle_found ? "HOLD" : "SCAN") : "    ");
    }

    OLED_ClearLine(52, 8);
    OLED_Printf(0, 52, "%s/%s D:%d",
        sys_mode == MODE_FIXED ? "FIXED" : "SCAN",
        sub_mode == SUBMODE_AUTO_AVOID ? "AUTO" : "MANL",
        danger_count);

    OLED_Display();
}

/* ==================== 主函数 ==================== */

int main(void)
{
    System_Init();

    /* 默认: 固定角度 + 智能避障 */
    sys_mode = MODE_FIXED;
    sub_mode = SUBMODE_AUTO_AVOID;

    Servo_SetAngle(SERVO_DEFAULT_ANGLE);

    while (1) {
        /* 按键扫描 (50ms周期, 响应<50ms) */
        Check_Buttons();

        /* 模式处理 */
        if (sys_mode == MODE_FIXED && sub_mode == SUBMODE_MANUAL) {
            if (HAL_GetTick() - last_distance_update >= 150) {
                last_distance_update = HAL_GetTick();
                Manual_Mode();
            }
        } else if (sys_mode == MODE_FIXED) {
            if (HAL_GetTick() - last_distance_update >= 100) {
                last_distance_update = HAL_GetTick();
                FixedAngle_Mode();
            }
        } else if (sys_mode == MODE_SCAN) {
            if (sub_mode == SUBMODE_AUTO_AVOID) {
                /* 自动避障: 扫描→定位→监测→遇障重扫 */
                if (!safe_angle_found) {
                    /* 简单扫描: 0→180→90 */
                    scan_count = 0;
                    UART_Printf("\r\n[SCAN START]\r\n");
                    for (uint16_t a = 0; a <= 180; a += SCAN_ANGLE_STEP) {
                        Servo_SetAngle((uint8_t)a);
                        HAL_Delay(SCAN_PAUSE_MS);
                        Ultrasonic_Trigger();
                        HAL_Delay(60);
                        float d = Ultrasonic_GetDistance();
                        const char *tag = (d > 0 && d <= ALARM_DISTANCE_CM) ? "DGR" :
                                         (d > ALARM_DISTANCE_CM) ? "SAF" : "INV";
                        OLED_ClearLine(32, 8);
                        OLED_Printf(0, 32, "Scan:%3d D:%.0f %s", a, d, tag);
                        OLED_Display();
                        if (d > 0 && d <= ALARM_DISTANCE_CM) {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [DANGER]\r\n", a, d);
                            system_status = STATUS_DANGER;
                            Indicator_SetDanger();
                            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
                            HAL_Delay(80);
                            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
                        } else if (d > ALARM_DISTANCE_CM) {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [SAFE]\r\n", a, d);
                            system_status = STATUS_SAFE;
                            Indicator_SetSafe();
                        } else {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [INVALID]\r\n", a, d);
                        }
                        scan_distances[scan_count++] = d;
                    }
                    for (int16_t a = 180; a >= 0; a -= SCAN_ANGLE_STEP) {
                        Servo_SetAngle((uint8_t)a);
                        HAL_Delay(SCAN_PAUSE_MS);
                        Ultrasonic_Trigger();
                        HAL_Delay(60);
                        float d = Ultrasonic_GetDistance();
                        const char *tag2 = (d > 0 && d <= ALARM_DISTANCE_CM) ? "DGR" :
                                          (d > ALARM_DISTANCE_CM) ? "SAF" : "INV";
                        OLED_ClearLine(32, 8);
                        OLED_Printf(0, 32, "Scan:%3d D:%.0f %s", a, d, tag2);
                        OLED_Display();
                        if (d > 0 && d <= ALARM_DISTANCE_CM) {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [DANGER]\r\n", a, d);
                            system_status = STATUS_DANGER;
                            Indicator_SetDanger();
                            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
                            HAL_Delay(80);
                            HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
                        } else if (d > ALARM_DISTANCE_CM) {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [SAFE]\r\n", a, d);
                            system_status = STATUS_SAFE;
                            Indicator_SetSafe();
                        } else {
                            UART_Printf("ANGLE:%3d DIST:%.1f cm [INVALID]\r\n", a, d);
                        }
                        scan_distances[a/SCAN_ANGLE_STEP] = d;
                    }
                    float best;
                    Find_Safe_Angle(&best);
                    tracking_angle = (uint8_t)best;
                    Servo_SetAngle(tracking_angle);
                    safe_angle_found = 1;
                    danger_count = 0;
                    UART_Printf("[SCAN DONE] Safe: %d\r\n\r\n", tracking_angle);
                }
                /* 监测当前方向 */
                Servo_SetAngle(tracking_angle);
                if (HAL_GetTick() - last_distance_update >= 200) {
                    last_distance_update = HAL_GetTick();
                    Ultrasonic_Trigger();
                    HAL_Delay(60);
                    float dist = Ultrasonic_GetFilteredDistance();
                    if (dist > 0 && dist <= ALARM_DISTANCE_CM) {
                        system_status = STATUS_DANGER;
                        Indicator_SetDanger();
                        if (danger_count < 20) danger_count++;
                    } else if (dist > ALARM_DISTANCE_CM) {
                        system_status = STATUS_SAFE;
                        Indicator_SetSafe();
                        if (danger_count > 0) danger_count--;
                    }
                    /* 危险计数达阈值→重扫 */
                    if (danger_count >= 10) {
                        safe_angle_found = 0;
                        scan_in_progress = 0;
                        danger_count = 0;
                    }
                }
            } else {
                /* SCAN + MANUAL = 连续扫描模式 (扩展功能1) */
                if (HAL_GetTick() - last_distance_update >= SCAN_PAUSE_MS) {
                    last_distance_update = HAL_GetTick();
                    ContinuousScan_Step();
                }
            }
        }

        /* 蜂鸣器/LED 状态更新 */
        if (HAL_GetTick() - last_indicator_update >= 50) {
            last_indicator_update = HAL_GetTick();
            Indicator_Update();
        }

        /* OLED显示刷新 (1次/秒) */
        if (HAL_GetTick() - last_display_update >= 1000) {
            last_display_update = HAL_GetTick();
            Update_OLED();
        }
    }
}

/* ==================== 中断回调 ==================== */

/* 定时器输入捕获回调 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3) {
        Ultrasonic_IC_Callback(htim);
    }
}
