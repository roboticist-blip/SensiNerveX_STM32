/**
 * @file    NorFlash.c
 * @brief   T25S32 SPI NOR flash driver (standard SPI command set)
 * @version 2.0.1
 */
#include "NorFlash.h"
#include "Utils.h"

#define CMD_PAGE_PROGRAM   0x02U
#define CMD_READ           0x03U
#define CMD_READ_STATUS    0x05U
#define CMD_WRITE_ENABLE   0x06U
#define CMD_JEDEC_ID       0x9FU
#define CMD_RELEASE_PD     0xABU
#define CMD_BLOCK_ERASE    0xD8U

#define SR_BUSY            0x01U
#define SR_WEL             0x02U
#define SR_PROTECT_MASK    0x7CU

static SPI_HandleTypeDef *s_spi;

static void cs_low(void)  { HAL_GPIO_WritePin(NOR_CS_PORT, NOR_CS_PIN, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(NOR_CS_PORT, NOR_CS_PIN, GPIO_PIN_SET); }

static uint8_t tx(const uint8_t *d, uint16_t n)
{
    return HAL_SPI_Transmit(s_spi, (uint8_t *)d, n, SPI_TIMEOUT_MS) == HAL_OK;
}

static uint8_t rx(uint8_t *d, uint16_t n)
{
    return HAL_SPI_Receive(s_spi, d, n, SPI_TIMEOUT_MS) == HAL_OK;
}

static uint8_t command(uint8_t cmd)
{
    cs_low();
    uint8_t ok = tx(&cmd, 1U);
    cs_high();
    return ok;
}

static uint8_t read_status(uint8_t *sr)
{
    uint8_t cmd = CMD_READ_STATUS;
    cs_low();
    uint8_t ok = tx(&cmd, 1U) && rx(sr, 1U);
    cs_high();
    return ok;
}

static uint8_t send_addr_cmd(uint8_t cmd, uint32_t addr)
{
    uint8_t h[4] = { cmd, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
    return tx(h, 4U);
}

static uint8_t write_enable(void)
{
    uint8_t sr = 0U;
    return command(CMD_WRITE_ENABLE) && read_status(&sr) && (sr & SR_WEL);
}

uint8_t NOR_WaitReady(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t sr;
    do {
        if (!read_status(&sr)) return 0U;
        if (!(sr & SR_BUSY)) return 1U;
    } while ((HAL_GetTick() - t0) < timeout_ms);
    return 0U;
}

uint8_t NOR_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t cmd = CMD_JEDEC_ID;
    uint8_t id[3] = { 0U, 0U, 0U };
    uint8_t sr = 0U;

    s_spi = hspi;
    cs_high();
    command(CMD_RELEASE_PD);
    HAL_Delay(1U);
    if (!NOR_WaitReady(NOR_ERASE_TIMEOUT_MS)) return 0U;

    cs_low();
    uint8_t ok = tx(&cmd, 1U) && rx(id, 3U);
    cs_high();

    LOG_INF("NOR JEDEC id %02X %02X %02X", id[0], id[1], id[2]);
    if (!ok || id[0] == 0x00U || id[0] == 0xFFU) return 0U;
    if (id[2] < 0x16U || id[2] > 0x18U) {
        LOG_ERR("NOR: unsupported capacity code 0x%02X", id[2]);
        return 0U;
    }
    if (read_status(&sr) && (sr & SR_PROTECT_MASK)) {
        LOG_ERR("NOR: block protect bits set (SR=0x%02X)", sr);
        return 0U;
    }
    return 1U;
}

uint8_t NOR_Read(uint32_t addr, void *dst, uint32_t len)
{
    if (!NOR_WaitReady(NOR_ERASE_TIMEOUT_MS)) return 0U;
    cs_low();
    uint8_t ok = send_addr_cmd(CMD_READ, addr) && rx((uint8_t *)dst, (uint16_t)len);
    cs_high();
    return ok;
}

uint8_t NOR_Program(uint32_t addr, const void *src, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)src;

    while (len > 0U) {
        uint32_t room  = NOR_PAGE_SIZE - (addr % NOR_PAGE_SIZE);
        uint32_t chunk = (len < room) ? len : room;

        if (!NOR_WaitReady(NOR_PROGRAM_TIMEOUT_MS) || !write_enable()) return 0U;
        cs_low();
        uint8_t ok = send_addr_cmd(CMD_PAGE_PROGRAM, addr) && tx(p, (uint16_t)chunk);
        cs_high();
        if (!ok) return 0U;

        addr += chunk;
        p    += chunk;
        len  -= chunk;
    }
    return 1U;
}

uint8_t NOR_EraseBlock64K(uint32_t addr)
{
    if (!NOR_WaitReady(NOR_ERASE_TIMEOUT_MS) || !write_enable()) return 0U;
    cs_low();
    uint8_t ok = send_addr_cmd(CMD_BLOCK_ERASE, addr);
    cs_high();
    return ok;
}
