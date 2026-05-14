#include "button.h"

static uint32_t btn1_last = 0, btn2_last = 0, btn3_last = 0, btn4_last = 0;
static uint8_t  btn1_state = 0, btn2_state = 0, btn3_state = 0, btn4_state = 0;
static uint8_t  btn1_pressed = 0, btn2_pressed = 0, btn3_pressed = 0, btn4_pressed = 0;

#define DEBOUNCE_MS 20
#define COOLDOWN_MS 200

static uint8_t ReadBtn(uint32_t *last, uint8_t *state, uint8_t *pressed,
                       GPIO_TypeDef *port, uint16_t pin)
{
    uint32_t now = HAL_GetTick();
    uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET);
    uint8_t result = 0;

    if (raw && *state == 0 && (now - *last > COOLDOWN_MS)) {
        HAL_Delay(DEBOUNCE_MS);
        if (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) {
            *pressed = 1;
            *last = now;
        }
    }
    *state = raw;
    return result;
}

static uint8_t IsPressed(uint8_t *pressed)
{
    if (*pressed) { *pressed = 0; return 1; }
    return 0;
}

void Button_Init(void)
{
    btn1_last = btn2_last = btn3_last = btn4_last = 0;
    btn1_pressed = btn2_pressed = btn3_pressed = btn4_pressed = 0;
}

void Button_Scan(void)
{
    ReadBtn(&btn1_last, &btn1_state, &btn1_pressed, BTN1_GPIO_PORT, BTN1_GPIO_PIN);
    ReadBtn(&btn2_last, &btn2_state, &btn2_pressed, BTN2_GPIO_PORT, BTN2_GPIO_PIN);
    ReadBtn(&btn3_last, &btn3_state, &btn3_pressed, BTN3_GPIO_PORT, BTN3_GPIO_PIN);
    ReadBtn(&btn4_last, &btn4_state, &btn4_pressed, BTN4_GPIO_PORT, BTN4_GPIO_PIN);
}

uint8_t Button1_IsPressed(void) { return IsPressed(&btn1_pressed); }
uint8_t Button2_IsPressed(void) { return IsPressed(&btn2_pressed); }
uint8_t Button3_IsPressed(void) { return IsPressed(&btn3_pressed); }
uint8_t Button4_IsPressed(void) { return IsPressed(&btn4_pressed); }
