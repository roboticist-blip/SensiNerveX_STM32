/**
 * @file    DataLogger.h
 * @brief   Binary record logger on the T25S32 NOR flash, exported as CSV over UART
 *
 * Three append-only regions (a region stops when full, nothing is overwritten):
 *   LOG   2 MB   32-byte records    window results and FL round summaries
 *   DATA  1 MB   2048-byte records  500-value feature vectors   (capture mode)
 *   IMU   1 MB   32-byte records    100 Hz raw samples          (capture mode)
 *
 * @version 2.0.1
 */
#ifndef DATALOGGER_H
#define DATALOGGER_H

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "Config.h"

typedef enum { DLOG_LOG = 0, DLOG_DATA = 1, DLOG_IMU = 2, DLOG_REGIONS = 3 } DataLogger_Region_t;

typedef struct {
    uint32_t used[DLOG_REGIONS];
    uint32_t capacity[DLOG_REGIONS];
    uint32_t dropped;
    uint32_t write_errors;
    uint16_t session;
    uint8_t  ready;
    uint8_t  capture;
} DataLogger_Stats_t;

uint8_t DataLogger_Init(SPI_HandleTypeDef *hspi);

void DataLogger_LogWindow(uint32_t seq, uint32_t millis, float pitch, float roll,
                          uint8_t pred, const float prob[NN_OUTPUT_SIZE], uint8_t label);
void DataLogger_LogFLRound(uint32_t round, uint32_t millis, float mean_loss,
                           uint32_t total_samples, uint8_t server_connected);
void DataLogger_LogRawWindow(uint32_t seq, uint32_t millis, uint8_t label, uint8_t pred,
                             const float prob[NN_OUTPUT_SIZE], const float *features);
void DataLogger_LogRawIMU(uint32_t seq, uint32_t micros,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          uint8_t label, uint8_t pred);

void DataLogger_SetCapture(uint8_t on);
void DataLogger_GetStats(DataLogger_Stats_t *out);
void DataLogger_Dump(DataLogger_Region_t region);   /* blocking */
void DataLogger_Erase(void);                        /* blocking */

#endif /* DATALOGGER_H */
