/**
 * @file    main.c
 * @brief   SensiNerveX — STM32F405 federated learning vibration node
 * @version 2.0.1
 *
 * Hardware (STM32F405RGT6, 168 MHz from 8 MHz HSE):
 *   IMU    BMI270 on SPI1       PA4=CS PA5=SCK PA6=MISO PA7=MOSI PB0=INT1
 *   Flash  T25S32 on SPI2       PB12=CS PB13=SCK PB14=MISO PB15=MOSI
 *   RS-485 THVD1450 on USART1   PA9=TX PA10=RX PA8=DE,/RE  (921600)
 *   Debug  USART2               PA2=TX PA3=RX              (115200)
 *   LEDs   PC8=blue PC9=red
 *
 * Debug UART commands:
 *   0 1 2  set label (normal, imbalance, looseness)
 *   u      upload now            r  reset FL client
 *   s      FL status             w  NN weight statistics
 *   c      calibrate gyroscope   R  raw capture on/off
 *   l      flash log statistics
 *   d D I  dump LOG, DATA, IMU as CSV
 *   E      erase flash log (confirm with y)
 */

#include "main.h"
#include "stm32f4xx_hal.h"

#include "Config.h"
#include "Utils.h"
#include "BMI270.h"
#include "RS485.h"
#include "StatusLED.h"
#include "ComplementaryFilter.h"
#include "FeatureExtractor.h"
#include "NeuralNetwork.h"
#include "FederatedClient.h"
#include "Serialization.h"
#include "AppModule.h"
#include "DataLogger.h"

#include <stdio.h>
#include <string.h>


SPI_HandleTypeDef  hspi1;
SPI_HandleTypeDef  hspi2;
UART_HandleTypeDef huart1;   
UART_HandleTypeDef huart2;    
TIM_HandleTypeDef  htim2;     

static BMI270_Handle_t    s_imu;

static CF_State_t         s_cf_state;

static FE_State_t         s_fe;

static NN_Handle_t        s_nn;

/* CCM RAM: not zeroed at startup, cleared by FLC_Init() */
static FLC_Handle_t       s_flc __attribute__((section(".ccmbss")));

static IMU_Data_t         s_imu_data;

static CF_Output_t        s_cf_out;

static float              s_feature_vec[FEATURE_VECTOR_SIZE];

volatile uint8_t g_sample_flag = 0U;

volatile uint8_t g_uart_rx_byte = 0U;
volatile uint8_t g_uart_rx_ready = 0U;

static uint8_t s_current_label = CLASS_NORMAL;


static uint32_t s_window_count      = 0UL; 
static uint32_t s_imu_sample_count  = 0UL; 

static uint8_t s_latest_pred        = CLASS_NORMAL;
static uint32_t s_last_window_ms    = 0UL;
static uint32_t s_last_sample_ms    = 0UL;
static uint8_t  s_capture           = 0U;
static uint8_t  s_erase_armed       = 0U;

static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI_Init(SPI_HandleTypeDef *hspi, SPI_TypeDef *inst, uint32_t prescaler);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);

static void App_Init(void);
static void App_HandleUARTCommand(uint8_t cmd);
static void App_ResetWindow(void);

static void Mod_ImuSample_Tick(void);
static void Mod_FeatureWindow_Tick(void);
static void Mod_FLC_Tick(void);
static void Mod_UartCommand_Tick(void);

static const AppModule_t s_mod_imu     = { .name = "IMUSample",     .init = NULL, .tick = Mod_ImuSample_Tick };
static const AppModule_t s_mod_feature = { .name = "FeatureWindow", .init = NULL, .tick = Mod_FeatureWindow_Tick };
static const AppModule_t s_mod_flc     = { .name = "FLClient",      .init = NULL, .tick = Mod_FLC_Tick };
static const AppModule_t s_mod_uart    = { .name = "UARTCommand",   .init = NULL, .tick = Mod_UartCommand_Tick };


int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_SPI_Init(&hspi1, SPI1, SPI_BAUDRATEPRESCALER_16);   /* 5.25 MHz, BMI270 */
    MX_SPI_Init(&hspi2, SPI2, SPI_BAUDRATEPRESCALER_2);    /* 21 MHz, NOR flash */
    MX_USART2_UART_Init();
    MX_USART1_UART_Init();
    MX_TIM2_Init();

    LED_Write(1U, 1U);
    HAL_Delay(200U);
    LED_Write(0U, 0U);

    LOG_INF("=== SensiNerveX v%s ===", FW_VERSION);

    App_Init();

    HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_uart_rx_byte, 1U);

    Utils_PrintMemoryStats();
    LOG_INF("App: %u modules registered, entering main loop", AppModule_Count());

    s_last_sample_ms = Utils_GetMillis();

    while (1) {
        AppModule_TickAll();
        LED_Update(Utils_GetMillis());
    }
}

static void Mod_ImuSample_Tick(void)
{
    if (!g_sample_flag) {
        if ((int32_t)(Utils_GetMillis() - s_last_sample_ms) > (int32_t)IMU_TIMEOUT_MS) {
            LOG_ERR("IMU: no data-ready on INT1 (PB0)");
            s_last_sample_ms = Utils_GetMillis() + 1000U;
        }
        return;
    }
    g_sample_flag = 0U;

    uint32_t t_start = Utils_GetMicros();

    if (BMI270_Read(&s_imu, &s_imu_data) != BMI270_OK) {
        LOG_ERR("IMU read fail at window_cnt=%lu", s_window_count);
        return;
    }
    s_last_sample_ms = Utils_GetMillis();

    CF_Update(&s_cf_state, &s_imu_data, &s_cf_out);

    FE_Push(&s_fe, &s_cf_out);

    s_imu_sample_count++;

    DataLogger_LogRawIMU(s_imu_sample_count, t_start,
                         s_imu_data.ax, s_imu_data.ay, s_imu_data.az,
                         s_imu_data.gx, s_imu_data.gy, s_imu_data.gz,
                         s_current_label, s_latest_pred);

    LOG_VRB("IMU+CF+Push: %lu µs | pitch=%.2f roll=%.2f",
            Utils_ElapsedMicros(t_start),
            (double)s_cf_out.pitch,
            (double)s_cf_out.roll);
}

static void Mod_FeatureWindow_Tick(void)
{
    uint32_t now_ms = Utils_GetMillis();
    if (!(FE_IsWindowReady(&s_fe) &&
          (now_ms - s_last_window_ms >= FEATURE_WINDOW_SECONDS * 1000U))) {
        return;
    }

    s_last_window_ms = now_ms;
    uint32_t t_feat = Utils_GetMicros();

    uint8_t ok = FE_BuildFeatureVector(&s_fe, s_feature_vec);
    if (!ok) {
        LOG_ERR("Feature build failed");
        return;
    }
    uint32_t t_feat_us = Utils_ElapsedMicros(t_feat);

    uint32_t t_infer = Utils_GetMicros();
    NN_Forward(&s_nn, s_feature_vec);
    uint8_t pred = NN_Predict(&s_nn);
    uint32_t t_infer_us = Utils_ElapsedMicros(t_infer);

    s_latest_pred = pred;

    s_window_count++;

    LOG_INF("Window #%lu | Pred=%u [N=%.3f I=%.3f L=%.3f] | "
            "feat=%lu µs infer=%lu µs",
            s_window_count, pred,
            (double)s_nn.a2[CLASS_NORMAL],
            (double)s_nn.a2[CLASS_IMBALANCE],
            (double)s_nn.a2[CLASS_LOOSENESS],
            t_feat_us, t_infer_us);

    LED_SetClass(pred);

    DataLogger_LogWindow(s_window_count, now_ms,
                          s_cf_out.pitch, s_cf_out.roll, pred,
                          s_nn.a2, s_current_label);

    DataLogger_LogRawWindow(s_window_count, now_ms,
                             s_current_label, pred,
                             s_nn.a2, s_feature_vec);

    if (s_flc.state == FLC_STATE_IDLE ||
        s_flc.state == FLC_STATE_COLLECTING) {

        uint8_t submitted = FLC_SubmitSample(
            &s_flc, s_feature_vec, s_current_label);

        if (submitted) {
            LOG_INF("FL: submitted window #%lu with label=%u "
                    "(%u/%u buffered)",
                    s_window_count, s_current_label,
                    s_flc.train_buf.count, FL_LOCAL_EPOCHS);
        }
    }
}

static void Mod_FLC_Tick(void)
{
    if (!(s_flc.state == FLC_STATE_TRAINING ||
          s_flc.state == FLC_STATE_UPLOADING ||
          s_flc.state == FLC_STATE_DOWNLOADING ||
          s_flc.state == FLC_STATE_ERROR)) {
        return;
    }

    uint32_t round_before = s_flc.round_count;

    uint32_t t0 = Utils_GetMillis();

    LED_SetBusy(1U);
    FLC_Tick(&s_flc);
    LED_SetBusy(0U);

    /* A long transfer leaves a gap in the sample stream */
    if (Utils_GetMillis() - t0 > 100U) {
        App_ResetWindow();
    }

    if (s_flc.round_count != round_before) {
        DataLogger_LogFLRound(s_flc.round_count, Utils_GetMillis(),
                               s_flc.last_round_loss, s_flc.total_samples,
                               s_flc.server_connected);
    }
}

static void Mod_UartCommand_Tick(void)
{
    if (!g_uart_rx_ready) {
        return;
    }
    g_uart_rx_ready = 0U;
    App_HandleUARTCommand(g_uart_rx_byte);
    HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_uart_rx_byte, 1U);
}

static void App_ResetWindow(void)
{
    CF_Init(&s_cf_state);
    FE_Init(&s_fe);
    s_last_window_ms = Utils_GetMillis();
    s_last_sample_ms = s_last_window_ms;
}

static void App_Init(void)
{
    Utils_TimerInit();
    Utils_SeedRNG(0xABCD1234UL);

    NN_Init(&s_nn);
    FLC_Init(&s_flc, &s_nn, &huart1);
    CF_Init(&s_cf_state);
    FE_Init(&s_fe);

    DataLogger_Init(&hspi2);

    BMI270_Status_t imu_ret = BMI270_Init(&s_imu, &hspi1);
    if (imu_ret != BMI270_OK) {
        LOG_ERR("BMI270 init FAILED (code %u), check SPI1 wiring", imu_ret);
        while (1) {
            LED_Write(0U, 1U);
            HAL_Delay(80U);
            LED_Write(0U, 0U);
            HAL_Delay(80U);
        }
    }

    AppModule_Register(&s_mod_imu);
    AppModule_Register(&s_mod_feature);
    AppModule_Register(&s_mod_flc);
    AppModule_Register(&s_mod_uart);
    AppModule_InitAll();

    LOG_INF("App_Init complete");
}

static void App_HandleUARTCommand(uint8_t cmd)
{
    if (cmd == '\r' || cmd == '\n') {
        return;
    }
    if (s_erase_armed) {
        s_erase_armed = 0U;
        if (cmd == 'y') {
            DataLogger_Erase();
            s_capture = 0U;
            App_ResetWindow();
        } else {
            LOG_INF("Erase cancelled");
        }
        return;
    }

    switch (cmd) {
        case '0':
            s_current_label = CLASS_NORMAL;
            LOG_INF("Label set → NORMAL");
            break;
        case '1':
            s_current_label = CLASS_IMBALANCE;
            LOG_INF("Label set → IMBALANCE");
            break;
        case '2':
            s_current_label = CLASS_LOOSENESS;
            LOG_INF("Label set → LOOSENESS");
            break;
        case 'u':
            FLC_TriggerUpload(&s_flc);
            break;
        case 'r':
            FLC_Reset(&s_flc);
            break;
        case 's':
            FLC_PrintStatus(&s_flc);
            break;
        case 'w':
            NN_PrintWeightStats(&s_nn);
            break;
        case 'c':
            LOG_INF("Calibrating, keep the board still...");
            if (BMI270_Calibrate(&s_imu) != BMI270_OK) {
                LOG_ERR("Calibration failed");
            }
            App_ResetWindow();
            break;
        case 'R':
            s_capture = !s_capture;
            DataLogger_SetCapture(s_capture);
            LOG_INF("Raw capture %s", s_capture ? "ON" : "OFF");
            break;
        case 'l': {
            DataLogger_Stats_t st;
            DataLogger_GetStats(&st);
            LOG_INF("Flash: ready=%u session=%u capture=%u dropped=%lu errors=%lu",
                    st.ready, st.session, st.capture, st.dropped, st.write_errors);
            LOG_INF("  LOG %lu/%lu  DATA %lu/%lu  IMU %lu/%lu",
                    st.used[DLOG_LOG], st.capacity[DLOG_LOG],
                    st.used[DLOG_DATA], st.capacity[DLOG_DATA],
                    st.used[DLOG_IMU], st.capacity[DLOG_IMU]);
            break;
        }
        case 'd':
        case 'D':
        case 'I':
            DataLogger_Dump(cmd == 'd' ? DLOG_LOG : (cmd == 'D' ? DLOG_DATA : DLOG_IMU));
            App_ResetWindow();
            break;
        case 'E':
            s_erase_armed = 1U;
            LOG_INF("Send 'y' to erase the flash log, any other key cancels");
            break;
        default:
            LOG_VRB("Unknown cmd: 0x%02X", cmd);
            break;
    }
}

/**
 * @brief  BMI270 data-ready on PB0 (INT1) paces sampling at 100 Hz.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BMI_INT_PIN) {
        g_sample_flag = 1U;
    }
}

/**
 * @brief  UART RX Complete callback — single byte received.
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        g_uart_rx_ready = 1U;
        /* Do NOT re-arm here — main loop does it after processing */
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        HAL_UART_Receive_IT(&huart2, (uint8_t *)&g_uart_rx_byte, 1U);
    }
}


/**
 * @brief  System Clock Configuration.
 *
 * Target: 168 MHz from 8 MHz HSE using PLL.
 *
 * PLL config:
 *   PLLM = 8    → VCO input = 8 MHz / 8 = 1 MHz
 *   PLLN = 336  → VCO output = 1 MHz × 336 = 336 MHz
 *   PLLP = 2    → System clock = 336 / 2 = 168 MHz
 *   PLLQ = 7    → USB/SDIO/RNG clock = 336 / 7 = 48 MHz
 *
 * Bus clocks:
 *   AHB  prescaler = 1  → HCLK = 168 MHz
 *   APB1 prescaler = 4  → PCLK1 = 42 MHz (timer clocks = 84 MHz)
 *   APB2 prescaler = 2  → PCLK2 = 84 MHz (timer clocks = 168 MHz)
 *
 * Flash latency: 5 wait states (required for 168 MHz, 3.3 V)
 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM            = 8U;
    RCC_OscInitStruct.PLL.PLLN            = 336U;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ            = 7U;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK  |
                                       RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1  |
                                       RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

static void MX_SPI_Init(SPI_HandleTypeDef *hspi, SPI_TypeDef *inst, uint32_t prescaler)
{
    hspi->Instance               = inst;
    hspi->Init.Mode              = SPI_MODE_MASTER;
    hspi->Init.Direction         = SPI_DIRECTION_2LINES;
    hspi->Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi->Init.CLKPolarity       = SPI_POLARITY_LOW;    /* mode 0 */
    hspi->Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi->Init.NSS               = SPI_NSS_SOFT;
    hspi->Init.BaudRatePrescaler = prescaler;
    hspi->Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi->Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi->Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi->Init.CRCPolynomial     = 7U;
    HAL_SPI_Init(hspi);
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = UART_FL_BAUD;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static void MX_USART2_UART_Init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = UART_DEBUG_BAUD;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}

static void MX_TIM2_Init(void)
{
    /* TIM2: 32-bit free-running microsecond timer
     * APB1 timer clock = 84 MHz (2× PCLK1 when APB1 prescaler > 1)
     * Prescaler = 83 → timer ticks at 84 MHz / 84 = 1 MHz = 1 µs/tick */
    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = 83U;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = 0xFFFFFFFFUL;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_Base_Init(&htim2);
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    /* Safe idle levels before the pins become outputs */
    HAL_GPIO_WritePin(BMI_CS_PORT, BMI_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(NOR_CS_PORT, NOR_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
    LED_Write(0U, 0U);

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    g.Pin = BMI_CS_PIN | RS485_DE_PIN;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = NOR_CS_PIN;
    HAL_GPIO_Init(NOR_CS_PORT, &g);
    g.Pin = LED_BLUE_PIN | LED_RED_PIN;
    HAL_GPIO_Init(LED_PORT, &g);

    g.Pin  = BMI_INT_PIN;
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(BMI_INT_PORT, &g);
    HAL_NVIC_SetPriority(EXTI0_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}
