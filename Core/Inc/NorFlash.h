/**
 * @file    NorFlash.h
 * @brief   T25S32 4 MB SPI NOR flash driver (SPI2)
 *          CS=PB12, SCK=PB13, MISO=PB14, MOSI=PB15
 * @version 2.0.1
 */
#ifndef NORFLASH_H
#define NORFLASH_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "Config.h"

/* All functions return 1 on success, 0 on failure. Program and erase return
 * once the command is issued; the next operation waits for completion. */
uint8_t NOR_Init(SPI_HandleTypeDef *hspi);
uint8_t NOR_Read(uint32_t addr, void *dst, uint32_t len);
uint8_t NOR_Program(uint32_t addr, const void *src, uint32_t len);
uint8_t NOR_EraseBlock64K(uint32_t addr);
uint8_t NOR_WaitReady(uint32_t timeout_ms);

#endif /* NORFLASH_H */
