/* Config.h — central configuration for SensiNerveX */

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

#define FW_VERSION                 "2.0.1"

/* 0 = federated rounds over RS-485 with fed_server.py, 1 = local training only */
#define FL_STANDALONE_MODE         0U
#define FL_MAX_RETRIES             3U

#define SYS_CORE_CLOCK_HZ          168000000UL
#define IMU_SAMPLE_RATE_HZ         100U
#define IMU_SAMPLE_PERIOD_S        (1.0f / IMU_SAMPLE_RATE_HZ)
#define FEATURE_WINDOW_SECONDS     1U
#define FEATURE_WINDOW_SAMPLES     (IMU_SAMPLE_RATE_HZ * FEATURE_WINDOW_SECONDS)

#define FEATURE_VECTOR_SIZE        500U
#define IMU_RAW_AXES               6U
#define ZSCORE_EPSILON             1e-7f

#define CF_ALPHA                   0.98f
#define GRAVITY_MSS                9.80665f

#define NN_INPUT_SIZE              FEATURE_VECTOR_SIZE
#define NN_HIDDEN_SIZE             16U
#define NN_OUTPUT_SIZE             3U
#define NN_LEARNING_RATE           0.01f
#define NN_XAVIER_SCALE_HIDDEN     0.06324555f
#define NN_XAVIER_SCALE_OUTPUT     0.35355339f
#define NN_SOFTMAX_TEMP            1.0f
#define NN_GRAD_CLIP               5.0f

/**
 * Number of labeled windows collected before one local training round.
 * Lower = faster rounds but noisier gradients.
 * Higher = smoother gradients but more time before first upload.
 * Recommended: 10 for research, 5 for fast iteration during development.
 */
#define FL_LOCAL_EPOCHS            10U

#define FL_WEIGHT_COUNT            (NN_INPUT_SIZE * NN_HIDDEN_SIZE + \
                                    NN_HIDDEN_SIZE + \
                                    NN_HIDDEN_SIZE * NN_OUTPUT_SIZE + \
                                    NN_OUTPUT_SIZE)
#define FL_PACKET_MAGIC_UPLOAD     0xFE01U
#define FL_PACKET_MAGIC_DOWNLOAD   0xFE02U
#define FL_CRC16_POLY              0x1021U
#define FL_CRC16_INIT              0xFFFFU

#define UART_DEBUG_BAUD            115200U
#define UART_FL_BAUD               921600U
#define UART_TX_TIMEOUT_MS         100U
#define UART_RX_TIMEOUT_MS         5000U
#define UART_MAX_PAYLOAD_BYTES     (FL_WEIGHT_COUNT * 4U + 16U)

/* IMU: BMI270 on SPI1 */
#define IMU_ACCEL_SENSITIVITY      16384.0f   /* LSB/g at +/-2 g      */
#define IMU_GYRO_SENSITIVITY       65.536f    /* LSB/dps at +/-500    */
#define IMU_CALIBRATION_SAMPLES    200U
#define IMU_TIMEOUT_MS             200U
#define SPI_TIMEOUT_MS             100U

#define BMI_CS_PORT                GPIOA
#define BMI_CS_PIN                 GPIO_PIN_4
#define BMI_INT_PORT               GPIOB
#define BMI_INT_PIN                GPIO_PIN_0

/* T25S32 NOR flash on SPI2 */
#define NOR_CS_PORT                GPIOB
#define NOR_CS_PIN                 GPIO_PIN_12
#define NOR_PAGE_SIZE              256U
#define NOR_BLOCK_SIZE             0x10000U
#define NOR_PROGRAM_TIMEOUT_MS     20U
#define NOR_ERASE_TIMEOUT_MS       3000U

/* RS-485 driver enable (DE and /RE tied together) */
#define RS485_DE_PORT              GPIOA
#define RS485_DE_PIN               GPIO_PIN_8

/* Status LEDs */
#define LED_PORT                   GPIOC
#define LED_BLUE_PIN               GPIO_PIN_8
#define LED_RED_PIN                GPIO_PIN_9

/* 
 * SCALABILITY / MODULE FRAMEWORK
 *
 * main.c drives a small, fixed-size table of AppModule_t entries instead
 * of hand-written per-subsystem calls. Adding a new subsystem (another
 * sensor, a second storage backend, a Wi-Fi/BLE transport, ...) means
 * writing one Init/Tick pair and adding one line to the table in main.c —
 * the main loop itself never grows. See AppModule.h.
 */

#define APP_MAX_MODULES            8U

#define IMU_RING_BUFFER_DEPTH      128U
#define DEBUG_LOG_BUF_SIZE         128U
#define LOSS_HISTORY_LEN           16U

#define CLASS_NORMAL               0U
#define CLASS_IMBALANCE            1U
#define CLASS_LOOSENESS            2U

#define DEBUG_LEVEL                2U

_Static_assert(FEATURE_VECTOR_SIZE == 500U, "FEATURE_VECTOR_SIZE must be 500");
_Static_assert(FL_LOCAL_EPOCHS > 0U, "FL_LOCAL_EPOCHS must be >= 1");
_Static_assert(IMU_RING_BUFFER_DEPTH >= FEATURE_WINDOW_SAMPLES,
    "Ring buffer must hold at least one full window");
_Static_assert(APP_MAX_MODULES >= 4U,
    "APP_MAX_MODULES must fit all registered modules");

#endif /* CONFIG_H */