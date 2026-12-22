/**
 * @file    StatusLED.c
 * @brief   Two-LED status patterns
 * @version 2.0.1
 */
#include "StatusLED.h"
#include "stm32f4xx_hal.h"

static uint8_t s_class = CLASS_NORMAL;
static uint8_t s_busy;

void LED_Write(uint8_t blue, uint8_t red)
{
    HAL_GPIO_WritePin(LED_PORT, LED_BLUE_PIN, blue ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_RED_PIN,  red  ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void LED_Update(uint32_t now_ms)
{
    if (s_busy) {
        LED_Write(1U, 1U);
    } else if (s_class == CLASS_NORMAL) {
        LED_Write(1U, 0U);
    } else if (s_class == CLASS_IMBALANCE) {
        LED_Write(0U, 1U);
    } else {
        LED_Write(0U, (uint8_t)((now_ms / 125U) & 1U));
    }
}

void LED_SetClass(uint8_t class_idx) { s_class = class_idx; LED_Update(HAL_GetTick()); }
void LED_SetBusy(uint8_t busy)       { s_busy = busy;       LED_Update(HAL_GetTick()); }
