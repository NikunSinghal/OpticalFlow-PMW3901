/**
 * @file    pmw3901.c
 * @brief   SPI driver for PixArt PMW3901MB optical flow sensor (LiteWing Positioning Module).
 */

#include "pmw3901.h"
#include <string.h>

#ifdef HAL_SPI_MODULE_ENABLED

#define PMW3901_SPI_TIMEOUT_MS   10U
#define PMW3901_DELAY_MARKER     0xFFU

typedef struct {
    uint8_t reg;
    uint8_t val;
} pmw3901_reg_pair_t;

/*
 * PixArt PMW3901MB far-field performance optimization register sequence.
 * Entries with reg == 0xFF represent a millisecond delay of val ms.
 */
static const pmw3901_reg_pair_t pmw3901_init_seq[] = {
    {0x7F, 0x00},
    {0x61, 0xAD},
    {0x7F, 0x03},
    {0x40, 0x00},
    {0x7F, 0x05},
    {0x41, 0xB3},
    {0x43, 0xF1},
    {0x45, 0x14},
    {0x5B, 0x32},
    {0x5F, 0x34},
    {0x7B, 0x08},
    {0x7F, 0x06},
    {0x44, 0x1B},
    {0x40, 0xBF},
    {0x4E, 0x3F},
    {0x7F, 0x08},
    {0x65, 0x20},
    {0x6A, 0x18},
    {0x7F, 0x09},
    {0x4F, 0xAF},
    {0x5F, 0x40},
    {0x48, 0x80},
    {0x49, 0x80},
    {0x57, 0x77},
    {0x60, 0x78},
    {0x61, 0x78},
    {0x62, 0x08},
    {0x63, 0x50},
    {0x7F, 0x0A},
    {0x45, 0x60},
    {0x7F, 0x00},
    {0x4D, 0x11},
    {0x55, 0x80},
    {0x74, 0x21},
    {0x75, 0x1F},
    {0x4A, 0x78},
    {0x4B, 0x78},
    {0x44, 0x08},
    {0x45, 0x50},
    {0x64, 0xFF},
    {0x65, 0x1F},
    {0x7F, 0x14},
    {0x65, 0x67},
    {0x66, 0x08},
    {0x63, 0x70},
    {0x7F, 0x15},
    {0x48, 0x48},
    {0x7F, 0x07},
    {0x41, 0x0D},
    {0x43, 0x14},
    {0x4B, 0x0E},
    {0x45, 0x0F},
    {0x44, 0x42},
    {0x4C, 0x80},
    {0x7F, 0x10},
    {0x5B, 0x02},
    {0x7F, 0x07},
    {0x40, 0x41},
    {0x70, 0x00},
    {PMW3901_DELAY_MARKER, 10U},
    {0x32, 0x44},
    {0x7F, 0x07},
    {0x40, 0x40},
    {0x7F, 0x06},
    {0x62, 0xF0},
    {0x63, 0x00},
    {0x7F, 0x0D},
    {0x48, 0xC0},
    {0x6F, 0xD5},
    {0x7F, 0x00},
    {0x5B, 0xA0},
    {0x4E, 0xA8},
    {0x5A, 0x50},
    {0x40, 0x80},
    {PMW3901_DELAY_MARKER, 100U},
    {0x7F, 0x14},
    {0x65, 0x67},
    {0x7F, 0x00}
};

static inline void pmw_cs_low(PMW3901_HandleTypeDef *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void pmw_cs_high(PMW3901_HandleTypeDef *dev)
{
    HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

void PMW3901_DelayUsInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void PMW3901_DelayUs(uint32_t us)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U) {
        uint32_t start = DWT->CYCCNT;
        uint32_t ticks = us * (SystemCoreClock / 1000000U);
        while ((DWT->CYCCNT - start) < ticks) {
            __NOP();
        }
    } else {
        uint32_t cycles = us * (SystemCoreClock / 4000000U + 1U);
        while (cycles--) {
            __NOP();
        }
    }
}

HAL_StatusTypeDef PMW3901_ReadReg(PMW3901_HandleTypeDef *dev, uint8_t reg, uint8_t *val)
{
    if (!dev || !dev->hspi || !val) {
        return HAL_ERROR;
    }

    uint8_t addr = (uint8_t)(reg & 0x7FU);
    uint8_t rx = 0U;
    HAL_StatusTypeDef status;

    pmw_cs_low(dev);
    PMW3901_DelayUs(2U);

    status = HAL_SPI_Transmit(dev->hspi, &addr, 1U, PMW3901_SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        PMW3901_DelayUs(35U); /* t_SRAD */
        status = HAL_SPI_Receive(dev->hspi, &rx, 1U, PMW3901_SPI_TIMEOUT_MS);
    }

    PMW3901_DelayUs(2U);
    pmw_cs_high(dev);
    PMW3901_DelayUs(45U); /* t_SRR / t_SWR */

    if (status == HAL_OK) {
        *val = rx;
    }
    return status;
}

HAL_StatusTypeDef PMW3901_WriteReg(PMW3901_HandleTypeDef *dev, uint8_t reg, uint8_t val)
{
    if (!dev || !dev->hspi) {
        return HAL_ERROR;
    }

    uint8_t tx[2];
    tx[0] = (uint8_t)(reg | 0x80U);
    tx[1] = val;

    pmw_cs_low(dev);
    PMW3901_DelayUs(2U);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(dev->hspi, tx, 2U, PMW3901_SPI_TIMEOUT_MS);
    PMW3901_DelayUs(2U);
    pmw_cs_high(dev);
    PMW3901_DelayUs(45U); /* t_SWW / t_SWR */

    return status;
}

HAL_StatusTypeDef PMW3901_Init(PMW3901_HandleTypeDef *dev,
                               SPI_HandleTypeDef *hspi,
                               GPIO_TypeDef *cs_port,
                               uint16_t cs_pin)
{
    if (!dev || !hspi || !cs_port) {
        return HAL_ERROR;
    }

    memset(dev, 0, sizeof(*dev));
    dev->hspi = hspi;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;

    PMW3901_DelayUsInit();

    /* Power-on SPI port reset pulse */
    pmw_cs_high(dev);
    HAL_Delay(45U);

    pmw_cs_low(dev);
    HAL_Delay(1U);
    pmw_cs_high(dev);
    HAL_Delay(1U);

    /* Software power-up reset */
    if (PMW3901_WriteReg(dev, PMW3901_REG_POWER_UP_RESET, 0x5AU) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(5U);

    /* Read and verify Product ID and Inverse Product ID */
    if (PMW3901_ReadReg(dev, PMW3901_REG_PRODUCT_ID, &dev->product_id) != HAL_OK ||
        PMW3901_ReadReg(dev, PMW3901_REG_REVISION_ID, &dev->revision_id) != HAL_OK ||
        PMW3901_ReadReg(dev, PMW3901_REG_INV_PRODUCT_ID, &dev->inv_product_id) != HAL_OK) {
        return HAL_ERROR;
    }

    if (dev->product_id != PMW3901_PRODUCT_ID_VAL ||
        dev->inv_product_id != PMW3901_INV_PRODUCT_ID_VAL) {
        return HAL_ERROR;
    }

    /* Flush initial motion registers */
    uint8_t dummy = 0U;
    (void)PMW3901_ReadReg(dev, PMW3901_REG_MOTION, &dummy);
    (void)PMW3901_ReadReg(dev, PMW3901_REG_DELTA_X_L, &dummy);
    (void)PMW3901_ReadReg(dev, PMW3901_REG_DELTA_X_H, &dummy);
    (void)PMW3901_ReadReg(dev, PMW3901_REG_DELTA_Y_L, &dummy);
    (void)PMW3901_ReadReg(dev, PMW3901_REG_DELTA_Y_H, &dummy);

    /* Load PixArt far-field performance optimization registers */
    size_t count = sizeof(pmw3901_init_seq) / sizeof(pmw3901_init_seq[0]);
    for (size_t i = 0U; i < count; i++) {
        if (pmw3901_init_seq[i].reg == PMW3901_DELAY_MARKER) {
            HAL_Delay(pmw3901_init_seq[i].val);
        } else {
            if (PMW3901_WriteReg(dev, pmw3901_init_seq[i].reg, pmw3901_init_seq[i].val) != HAL_OK) {
                return HAL_ERROR;
            }
        }
    }

    dev->initialized = true;
    return HAL_OK;
}

HAL_StatusTypeDef PMW3901_ReadMotionBurst(PMW3901_HandleTypeDef *dev, PMW3901_MotionData *out)
{
    if (!dev || !dev->hspi || !out || !dev->initialized) {
        return HAL_ERROR;
    }

    uint8_t burst_cmd = (uint8_t)(PMW3901_REG_MOTION_BURST & 0x7FU);
    uint8_t raw[PMW3901_BURST_LEN] = {0};
    HAL_StatusTypeDef status;

    pmw_cs_low(dev);
    PMW3901_DelayUs(2U);

    status = HAL_SPI_Transmit(dev->hspi, &burst_cmd, 1U, PMW3901_SPI_TIMEOUT_MS);
    if (status == HAL_OK) {
        PMW3901_DelayUs(35U); /* t_SRAD_MOTBR */
        status = HAL_SPI_Receive(dev->hspi, raw, PMW3901_BURST_LEN, PMW3901_SPI_TIMEOUT_MS);
    }

    PMW3901_DelayUs(2U);
    pmw_cs_high(dev);
    PMW3901_DelayUs(5U); /* t_BEXIT */

    if (status != HAL_OK) {
        return status;
    }

    out->motion          = raw[0];
    out->observation     = raw[1];
    out->delta_x         = (int16_t)((uint16_t)raw[2] | ((uint16_t)raw[3] << 8));
    out->delta_y         = (int16_t)((uint16_t)raw[4] | ((uint16_t)raw[5] << 8));
    out->squal           = raw[6];
    out->raw_sum         = raw[7];
    out->max_raw         = raw[8];
    out->min_raw         = raw[9];
    out->shutter         = (uint16_t)(((uint16_t)raw[10] << 8) | (uint16_t)raw[11]);
    out->motion_detected = (raw[0] & 0x80U) != 0U;

    return HAL_OK;
}

#endif /* HAL_SPI_MODULE_ENABLED */
