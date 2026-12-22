/**
 * @file    RS485.h
 * @brief   Half-duplex RS-485 (THVD1450) on USART1: TX=PA9, RX=PA10, DE+/RE=PA8
 * @version 2.0.1
 */
#ifndef RS485_H
#define RS485_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "Config.h"

HAL_StatusTypeDef RS485_Send(UART_HandleTypeDef *huart, const uint8_t *data,
                             uint16_t len, uint32_t timeout_ms);
HAL_StatusTypeDef RS485_Receive(UART_HandleTypeDef *huart, uint8_t *data,
                                uint16_t len, uint32_t timeout_ms);
/* Discard stale bytes and clear receive errors */
void RS485_FlushRx(UART_HandleTypeDef *huart);

#endif /* RS485_H */
