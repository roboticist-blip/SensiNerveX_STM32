/**
 * @file    BMI270.h
 * @brief   BMI270 IMU driver (SPI1) for STM32F405
 *          CS=PA4, SCK=PA5, MISO=PA6, MOSI=PA7, INT1=PB0 (data ready)
 * @version 2.0.1
 */
#ifndef BMI270_H
#define BMI270_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "Config.h"

typedef struct {
    float ax, ay, az;   /* m/s^2 */
    float gx, gy, gz;   /* deg/s, bias compensated */
    float temp_c;       /* deg C */
} IMU_Data_t;

typedef struct {
    SPI_HandleTypeDef *hspi;
    float   gyro_bias_x, gyro_bias_y, gyro_bias_z;
    uint8_t initialized;
} BMI270_Handle_t;

typedef enum {
    BMI270_OK          = 0,
    BMI270_ERR_SPI     = 1,
    BMI270_ERR_CHIP_ID = 2,
    BMI270_ERR_CONFIG  = 3,
    BMI270_ERR_NOTINIT = 4,
} BMI270_Status_t;

extern const uint8_t  bmi270_config_file[];
extern const uint16_t bmi270_config_size;

BMI270_Status_t BMI270_Init(BMI270_Handle_t *h, SPI_HandleTypeDef *hspi);
BMI270_Status_t BMI270_Read(BMI270_Handle_t *h, IMU_Data_t *out);
/* Gyroscope bias calibration. The board must be completely still. */
BMI270_Status_t BMI270_Calibrate(BMI270_Handle_t *h);

#endif /* BMI270_H */
