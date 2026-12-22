/**
 * @file    StatusLED.h
 * @brief   Blue (PC8) and red (PC9) status LEDs, active high
 *
 *   NORMAL     blue on
 *   IMBALANCE  red on
 *   LOOSENESS  red blinking
 *   FL busy    blue and red on
 *   IMU fault  red blinking fast
 *
 * @version 2.0.1
 */
#ifndef STATUSLED_H
#define STATUSLED_H

#include <stdint.h>
#include "Config.h"

void LED_SetClass(uint8_t class_idx);
void LED_SetBusy(uint8_t busy);
void LED_Update(uint32_t now_ms);
void LED_Write(uint8_t blue, uint8_t red);

#endif /* STATUSLED_H */
