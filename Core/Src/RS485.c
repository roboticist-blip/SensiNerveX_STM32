/**
 * @file    RS485.c
 * @brief   Direction-controlled transfers for the THVD1450 transceiver
 * @version 2.0.1
 */
#include "RS485.h"

HAL_StatusTypeDef RS485_Send(UART_HandleTypeDef *huart, const uint8_t *data,
                             uint16_t len, uint32_t timeout_ms)
{
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_SET);
    /* HAL_UART_Transmit returns after transmission complete (TC), so the
     * last stop bit is on the wire before the driver is released */
    HAL_StatusTypeDef st = HAL_UART_Transmit(huart, (uint8_t *)data, len, timeout_ms);
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
    return st;
}

HAL_StatusTypeDef RS485_Receive(UART_HandleTypeDef *huart, uint8_t *data,
                                uint16_t len, uint32_t timeout_ms)
{
    return HAL_UART_Receive(huart, data, len, timeout_ms);
}

void RS485_FlushRx(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_OREFLAG(huart);   /* SR then DR read: clears ORE/NE/FE and RXNE */
}
