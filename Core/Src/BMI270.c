/**
 * @file    BMI270.c
 * @brief   BMI270 SPI driver: configuration upload, 100 Hz data-ready on INT1
 * @version 2.0.1
 */
#include "BMI270.h"
#include "Utils.h"

#define REG_CHIP_ID          0x00U
#define REG_ACC_DATA         0x0CU   /* acc x,y,z then gyr x,y,z, little-endian */
#define REG_INTERNAL_STATUS  0x21U
#define REG_TEMPERATURE      0x22U
#define REG_ACC_CONF         0x40U
#define REG_ACC_RANGE        0x41U
#define REG_GYR_CONF         0x42U
#define REG_GYR_RANGE        0x43U
#define REG_INT1_IO_CTRL     0x53U
#define REG_INT_LATCH        0x55U
#define REG_INT_MAP_DATA     0x58U
#define REG_INIT_CTRL        0x59U
#define REG_INIT_DATA        0x5EU
#define REG_PWR_CONF         0x7CU
#define REG_PWR_CTRL         0x7DU
#define REG_CMD              0x7EU

#define CHIP_ID_VALUE        0x24U
#define CMD_SOFT_RESET       0xB6U

static void cs_low(void)  { HAL_GPIO_WritePin(BMI_CS_PORT, BMI_CS_PIN, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(BMI_CS_PORT, BMI_CS_PIN, GPIO_PIN_SET); }

static BMI270_Status_t write_burst(BMI270_Handle_t *h, uint8_t reg,
                                   const uint8_t *data, uint16_t len)
{
    cs_low();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(h->hspi, &reg, 1U, SPI_TIMEOUT_MS);
    if (st == HAL_OK) {
        st = HAL_SPI_Transmit(h->hspi, (uint8_t *)data, len, 200U);
    }
    cs_high();
    return (st == HAL_OK) ? BMI270_OK : BMI270_ERR_SPI;
}

static BMI270_Status_t write_reg(BMI270_Handle_t *h, uint8_t reg, uint8_t val)
{
    BMI270_Status_t st = write_burst(h, reg, &val, 1U);
    HAL_Delay(1U);
    return st;
}

static BMI270_Status_t read_regs(BMI270_Handle_t *h, uint8_t reg,
                                 uint8_t *data, uint16_t len)
{
    /* SPI reads return one dummy byte before the data */
    uint8_t hdr[2] = { (uint8_t)(reg | 0x80U), 0U };
    cs_low();
    HAL_StatusTypeDef st = HAL_SPI_Transmit(h->hspi, hdr, 2U, SPI_TIMEOUT_MS);
    if (st == HAL_OK) {
        st = HAL_SPI_Receive(h->hspi, data, len, SPI_TIMEOUT_MS);
    }
    cs_high();
    return (st == HAL_OK) ? BMI270_OK : BMI270_ERR_SPI;
}

BMI270_Status_t BMI270_Init(BMI270_Handle_t *h, SPI_HandleTypeDef *hspi)
{
    uint8_t v = 0U;

    h->hspi = hspi;
    h->gyro_bias_x = h->gyro_bias_y = h->gyro_bias_z = 0.0f;
    h->initialized = 0U;

    /* A CS rising edge switches the interface from I2C to SPI */
    HAL_Delay(2U);
    (void)read_regs(h, REG_CHIP_ID, &v, 1U);
    HAL_Delay(1U);
    if (write_reg(h, REG_CMD, CMD_SOFT_RESET) != BMI270_OK) return BMI270_ERR_SPI;
    HAL_Delay(5U);
    (void)read_regs(h, REG_CHIP_ID, &v, 1U);
    HAL_Delay(1U);

    if (read_regs(h, REG_CHIP_ID, &v, 1U) != BMI270_OK) return BMI270_ERR_SPI;
    if (v != CHIP_ID_VALUE) {
        LOG_ERR("BMI270 chip id 0x%02X, expected 0x%02X", v, CHIP_ID_VALUE);
        return BMI270_ERR_CHIP_ID;
    }

    /* Configuration image upload */
    write_reg(h, REG_PWR_CONF, 0x00U);
    write_reg(h, REG_INIT_CTRL, 0x00U);
    if (write_burst(h, REG_INIT_DATA, bmi270_config_file, bmi270_config_size) != BMI270_OK) {
        return BMI270_ERR_SPI;
    }
    write_reg(h, REG_INIT_CTRL, 0x01U);
    HAL_Delay(30U);
    if (read_regs(h, REG_INTERNAL_STATUS, &v, 1U) != BMI270_OK) return BMI270_ERR_SPI;
    if ((v & 0x0FU) != 0x01U) {
        LOG_ERR("BMI270 init failed, INTERNAL_STATUS=0x%02X", v);
        return BMI270_ERR_CONFIG;
    }

    BMI270_Status_t st = BMI270_OK;
    st |= write_reg(h, REG_PWR_CTRL,     0x0EU);  /* accel, gyro, temperature on */
    st |= write_reg(h, REG_ACC_CONF,     0xA8U);  /* 100 Hz, normal filter       */
    st |= write_reg(h, REG_ACC_RANGE,    0x00U);  /* +/-2 g                      */
    st |= write_reg(h, REG_GYR_CONF,     0xE8U);  /* 100 Hz, normal filter       */
    st |= write_reg(h, REG_GYR_RANGE,    0x02U);  /* +/-500 dps                  */
    st |= write_reg(h, REG_INT1_IO_CTRL, 0x0AU);  /* output, push-pull, high     */
    st |= write_reg(h, REG_INT_LATCH,    0x00U);
    st |= write_reg(h, REG_INT_MAP_DATA, 0x04U);  /* data ready -> INT1          */
    st |= write_reg(h, REG_PWR_CONF,     0x02U);  /* advanced power save off     */
    if (st != BMI270_OK) return BMI270_ERR_SPI;

    HAL_Delay(50U);
    h->initialized = 1U;
    LOG_INF("BMI270 ready: 100 Hz, +/-2 g, +/-500 dps");
    return BMI270_OK;
}

static inline int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

BMI270_Status_t BMI270_Read(BMI270_Handle_t *h, IMU_Data_t *out)
{
    uint8_t b[12];
    uint8_t t[2];

    if (!h->initialized) return BMI270_ERR_NOTINIT;
    if (read_regs(h, REG_ACC_DATA, b, sizeof(b)) != BMI270_OK) return BMI270_ERR_SPI;
    if (read_regs(h, REG_TEMPERATURE, t, sizeof(t)) != BMI270_OK) return BMI270_ERR_SPI;

    const float a = GRAVITY_MSS / IMU_ACCEL_SENSITIVITY;
    const float g = 1.0f / IMU_GYRO_SENSITIVITY;

    out->ax = (float)le16(&b[0]) * a;
    out->ay = (float)le16(&b[2]) * a;
    out->az = (float)le16(&b[4]) * a;
    out->gx = (float)le16(&b[6])  * g - h->gyro_bias_x;
    out->gy = (float)le16(&b[8])  * g - h->gyro_bias_y;
    out->gz = (float)le16(&b[10]) * g - h->gyro_bias_z;
    out->temp_c = (float)le16(t) / 512.0f + 23.0f;
    return BMI270_OK;
}

BMI270_Status_t BMI270_Calibrate(BMI270_Handle_t *h)
{
    IMU_Data_t d;
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;

    if (!h->initialized) return BMI270_ERR_NOTINIT;
    h->gyro_bias_x = h->gyro_bias_y = h->gyro_bias_z = 0.0f;

    for (uint32_t i = 0U; i < IMU_CALIBRATION_SAMPLES; i++) {
        BMI270_Status_t st = BMI270_Read(h, &d);
        if (st != BMI270_OK) return st;
        sx += d.gx; sy += d.gy; sz += d.gz;
        HAL_Delay(1000U / IMU_SAMPLE_RATE_HZ);
    }

    h->gyro_bias_x = sx / (float)IMU_CALIBRATION_SAMPLES;
    h->gyro_bias_y = sy / (float)IMU_CALIBRATION_SAMPLES;
    h->gyro_bias_z = sz / (float)IMU_CALIBRATION_SAMPLES;
    LOG_INF("Gyro bias: X=%.4f Y=%.4f Z=%.4f dps",
            (double)h->gyro_bias_x, (double)h->gyro_bias_y, (double)h->gyro_bias_z);
    return BMI270_OK;
}
