/**
 * @file    vl53l1x.c
 * @brief   I2C driver for ST VL53L1X Time-of-Flight (ToF) sensor (LiteWing Positioning Module).
 */

#include "vl53l1x.h"
#include <string.h>

#ifdef HAL_I2C_MODULE_ENABLED

#define VL53L1X_I2C_TIMEOUT_MS                  20U

/* Register addresses (16-bit big-endian) */
#define VL53L1_SOFT_RESET                       0x0000U
#define VL53L1_VHV_CONFIG__TIMEOUT_LOOP_BOUND   0x0008U
#define VL53L1_VHV_CONFIG__INIT                 0x000BU
#define VL53L1_DEFAULT_CFG_START                0x002DU
#define VL53L1_GPIO_HV_MUX__CTRL                0x0030U
#define VL53L1_GPIO__TIO_HV_STATUS              0x0031U
#define VL53L1_PHASECAL_CONFIG__TIMEOUT_MACROP  0x004BU
#define VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_A   0x005EU
#define VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A     0x0060U
#define VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_B   0x0061U
#define VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B     0x0063U
#define VL53L1_SYSTEM__INTERMEASUREMENT_PERIOD  0x006CU
#define VL53L1_SD_CONFIG__WOI_SD0               0x0078U
#define VL53L1_SD_CONFIG__INITIAL_PHASE_SD0     0x007AU
#define VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH   0x0069U
#define VL53L1_SYSTEM__INTERRUPT_CLEAR          0x0086U
#define VL53L1_SYSTEM__MODE_START               0x0087U
#define VL53L1_RESULT__RANGE_STATUS             0x0089U
#define VL53L1_RESULT__OSC_CALIBRATE_VAL        0x00DEU
#define VL53L1_FIRMWARE__SYSTEM_STATUS          0x00E5U
#define VL53L1_IDENTIFICATION__MODEL_ID         0x010FU

/*
 * Official ST ULD 91-byte default configuration block (registers 0x002D..0x0087).
 */
static const uint8_t vl53l1x_default_config[91] = {
    0x00, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08,
    0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x0F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0B, 0x00, 0x00, 0x02,
    0x0A, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01,
    0xDB, 0x0F, 0x01, 0xF1, 0x0D, 0x01, 0x68, 0x00, 0x80, 0x08,
    0xB8, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x89, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00,
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x01,
    0x40
};

/* ST ULD raw-to-application range status translation table */
static const uint8_t vl53l1x_status_rtn[24] = {
    255, 255, 255,   5,   2,   4,   1,   7,   3,   0,
    255, 255,   9,  13, 255, 255, 255, 255,  10,   6,
    255, 255,  11,  12
};

static HAL_StatusTypeDef wr_byte(VL53L1X_HandleTypeDef *dev, uint16_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(dev->hi2c, dev->dev_addr_8bit, reg,
                             I2C_MEMADD_SIZE_16BIT, &val, 1U, VL53L1X_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef wr_word(VL53L1X_HandleTypeDef *dev, uint16_t reg, uint16_t val)
{
    uint8_t buf[2] = { (uint8_t)(val >> 8U), (uint8_t)(val & 0xFFU) };
    return HAL_I2C_Mem_Write(dev->hi2c, dev->dev_addr_8bit, reg,
                             I2C_MEMADD_SIZE_16BIT, buf, 2U, VL53L1X_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef wr_dword(VL53L1X_HandleTypeDef *dev, uint16_t reg, uint32_t val)
{
    uint8_t buf[4] = {
        (uint8_t)((val >> 24U) & 0xFFU),
        (uint8_t)((val >> 16U) & 0xFFU),
        (uint8_t)((val >> 8U)  & 0xFFU),
        (uint8_t)(val & 0xFFU)
    };
    return HAL_I2C_Mem_Write(dev->hi2c, dev->dev_addr_8bit, reg,
                             I2C_MEMADD_SIZE_16BIT, buf, 4U, VL53L1X_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef rd_byte(VL53L1X_HandleTypeDef *dev, uint16_t reg, uint8_t *val)
{
    return HAL_I2C_Mem_Read(dev->hi2c, dev->dev_addr_8bit, reg,
                            I2C_MEMADD_SIZE_16BIT, val, 1U, VL53L1X_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef rd_word(VL53L1X_HandleTypeDef *dev, uint16_t reg, uint16_t *val)
{
    uint8_t buf[2] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(dev->hi2c, dev->dev_addr_8bit, reg,
                                            I2C_MEMADD_SIZE_16BIT, buf, 2U, VL53L1X_I2C_TIMEOUT_MS);
    if (st == HAL_OK) {
        *val = (uint16_t)(((uint16_t)buf[0] << 8U) | buf[1]);
    }
    return st;
}

static HAL_StatusTypeDef set_distance_mode(VL53L1X_HandleTypeDef *dev, VL53L1X_DistanceMode mode)
{
    HAL_StatusTypeDef st = HAL_OK;
    if (mode == VL53L1X_DIST_SHORT) {
        st |= wr_byte(dev, VL53L1_PHASECAL_CONFIG__TIMEOUT_MACROP, 0x14U);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A, 0x07U);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B, 0x05U);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH, 0x38U);
        st |= wr_word(dev, VL53L1_SD_CONFIG__WOI_SD0, 0x0705U);
        st |= wr_word(dev, VL53L1_SD_CONFIG__INITIAL_PHASE_SD0, 0x0606U);
    } else {
        st |= wr_byte(dev, VL53L1_PHASECAL_CONFIG__TIMEOUT_MACROP, 0x0AU);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0FU);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VCSEL_PERIOD_B, 0x0DU);
        st |= wr_byte(dev, VL53L1_RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8U);
        st |= wr_word(dev, VL53L1_SD_CONFIG__WOI_SD0, 0x0F0DU);
        st |= wr_word(dev, VL53L1_SD_CONFIG__INITIAL_PHASE_SD0, 0x0E0EU);
    }
    return (st == HAL_OK) ? HAL_OK : HAL_ERROR;
}

static HAL_StatusTypeDef set_timing_budget(VL53L1X_HandleTypeDef *dev,
                                           VL53L1X_DistanceMode mode,
                                           VL53L1X_TimingBudgetMs tb)
{
    uint16_t macro_a = 0x00ADU;
    uint16_t macro_b = 0x00C6U;

    if (mode == VL53L1X_DIST_SHORT) {
        switch (tb) {
            case VL53L1X_TB_20MS:  macro_a = 0x0051U; macro_b = 0x0030U; break;
            case VL53L1X_TB_33MS:  macro_a = 0x00D6U; macro_b = 0x00D6U; break;
            case VL53L1X_TB_50MS:  macro_a = 0x01AEU; macro_b = 0x01E8U; break;
            case VL53L1X_TB_100MS: macro_a = 0x02E1U; macro_b = 0x0388U; break;
            default: return HAL_ERROR;
        }
    } else {
        switch (tb) {
            /* Long mode datasheet minimum is 33 ms; clamp 20 ms up to 33 ms safely */
            case VL53L1X_TB_20MS:
            case VL53L1X_TB_33MS:  macro_a = 0x0060U; macro_b = 0x006EU; break;
            case VL53L1X_TB_50MS:  macro_a = 0x00ADU; macro_b = 0x00C6U; break;
            case VL53L1X_TB_100MS: macro_a = 0x01CCU; macro_b = 0x01EAU; break;
            default: return HAL_ERROR;
        }
    }

    if (wr_word(dev, VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_A, macro_a) != HAL_OK) {
        return HAL_ERROR;
    }
    if (wr_word(dev, VL53L1_RANGE_CONFIG__TIMEOUT_MACROP_B, macro_b) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef set_intermeasurement_ms(VL53L1X_HandleTypeDef *dev, uint32_t period_ms)
{
    uint16_t clock_pll = 0U;
    if (rd_word(dev, VL53L1_RESULT__OSC_CALIBRATE_VAL, &clock_pll) != HAL_OK) {
        return HAL_ERROR;
    }
    clock_pll &= 0x03FFU;
    if (clock_pll == 0U) {
        clock_pll = 370U;
    }
    uint32_t im_val = (uint32_t)((float)clock_pll * (float)period_ms * 1.075f);
    return wr_dword(dev, VL53L1_SYSTEM__INTERMEASUREMENT_PERIOD, im_val);
}

HAL_StatusTypeDef VL53L1X_ClearInterrupt(VL53L1X_HandleTypeDef *dev)
{
    if (!dev || !dev->hi2c) {
        return HAL_ERROR;
    }
    return wr_byte(dev, VL53L1_SYSTEM__INTERRUPT_CLEAR, 0x01U);
}

HAL_StatusTypeDef VL53L1X_StartRanging(VL53L1X_HandleTypeDef *dev)
{
    if (!dev || !dev->hi2c) {
        return HAL_ERROR;
    }
    return wr_byte(dev, VL53L1_SYSTEM__MODE_START, 0x40U);
}

HAL_StatusTypeDef VL53L1X_StopRanging(VL53L1X_HandleTypeDef *dev)
{
    if (!dev || !dev->hi2c) {
        return HAL_ERROR;
    }
    return wr_byte(dev, VL53L1_SYSTEM__MODE_START, 0x00U);
}

static HAL_StatusTypeDef fail_init(VL53L1X_HandleTypeDef *dev, VL53L1X_ErrorCode err)
{
    dev->initialized = false;
    dev->last_error = err;
    dev->i2c_error_code = (dev->hi2c != NULL) ? HAL_I2C_GetError(dev->hi2c) : 0U;
    return HAL_ERROR;
}

HAL_StatusTypeDef VL53L1X_CheckForDataReady(VL53L1X_HandleTypeDef *dev, bool *ready)
{
    if (!dev || !dev->hi2c || !ready || !dev->initialized) {
        return HAL_ERROR;
    }
    uint8_t status_reg = 0U;
    if (rd_byte(dev, VL53L1_GPIO__TIO_HV_STATUS, &status_reg) != HAL_OK) {
        *ready = false;
        dev->last_error = VL53L1X_ERR_I2C_RUNTIME;
        dev->i2c_error_code = HAL_I2C_GetError(dev->hi2c);
        return HAL_ERROR;
    }
    *ready = ((status_reg & 0x01U) == dev->int_polarity);
    return HAL_OK;
}

HAL_StatusTypeDef VL53L1X_ReadResult(VL53L1X_HandleTypeDef *dev, VL53L1X_Result *result)
{
    if (!dev || !dev->hi2c || !result || !dev->initialized) {
        return HAL_ERROR;
    }

    uint8_t buf[17] = {0};
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(dev->hi2c, dev->dev_addr_8bit,
                                            VL53L1_RESULT__RANGE_STATUS,
                                            I2C_MEMADD_SIZE_16BIT,
                                            buf, sizeof(buf), VL53L1X_I2C_TIMEOUT_MS);
    if (st != HAL_OK) {
        dev->last_error = VL53L1X_ERR_I2C_RUNTIME;
        dev->i2c_error_code = HAL_I2C_GetError(dev->hi2c);
        return st;
    }

    uint8_t raw_status = (uint8_t)(buf[0] & 0x1FU);
    result->range_status = (raw_status < 24U) ? vl53l1x_status_rtn[raw_status] : VL53L1X_STATUS_INVALID;
    result->ambient_kcps = (uint16_t)(((uint16_t)buf[7]  << 8U) | buf[8]) * 8U;
    result->distance_mm  = (uint16_t)(((uint16_t)buf[13] << 8U) | buf[14]);
    result->signal_kcps  = (uint16_t)(((uint16_t)buf[15] << 8U) | buf[16]) * 8U;
    result->valid        = (result->range_status == VL53L1X_STATUS_VALID);

    (void)VL53L1X_ClearInterrupt(dev);
    return HAL_OK;
}

HAL_StatusTypeDef VL53L1X_Init(VL53L1X_HandleTypeDef *dev,
                               I2C_HandleTypeDef *hi2c,
                               VL53L1X_DistanceMode mode,
                               VL53L1X_TimingBudgetMs timing_budget_ms)
{
    if (!dev || !hi2c) {
        return HAL_ERROR;
    }

    memset(dev, 0, sizeof(*dev));
    dev->hi2c = hi2c;
    dev->dev_addr_8bit = VL53L1X_I2C_ADDR_8BIT;
    dev->distance_mode = mode;
    dev->timing_budget_ms = timing_budget_ms;

    /* Check I2C bus presence before reset (fast timeout so missing sensor does not stall loop) */
    if (HAL_I2C_IsDeviceReady(dev->hi2c, dev->dev_addr_8bit, 2U, 5U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_NOT_READY);
    }

    /* Software reset and wait for firmware boot */
    if (wr_byte(dev, VL53L1_SOFT_RESET, 0x00U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_RESET);
    }
    HAL_Delay(2U);
    if (wr_byte(dev, VL53L1_SOFT_RESET, 0x01U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_RESET);
    }
    HAL_Delay(5U);

    uint32_t t0 = HAL_GetTick();
    uint8_t boot_state = 0U;
    while ((HAL_GetTick() - t0) < 500U) {
        if (rd_byte(dev, VL53L1_FIRMWARE__SYSTEM_STATUS, &boot_state) == HAL_OK) {
            if ((boot_state & 0x01U) != 0U) {
                break;
            }
        }
        HAL_Delay(2U);
    }
    if ((boot_state & 0x01U) == 0U) {
        return fail_init(dev, VL53L1X_ERR_BOOT_TIMEOUT);
    }

    if (rd_word(dev, VL53L1_IDENTIFICATION__MODEL_ID, &dev->model_id) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_MODEL_ID);
    }
    if (dev->model_id != VL53L1X_MODEL_ID_EXPECTED) {
        return fail_init(dev, VL53L1X_ERR_MODEL_ID);
    }

    /* Load ST ULD 91-byte default configuration */
    if (HAL_I2C_Mem_Write(dev->hi2c, dev->dev_addr_8bit,
                          VL53L1_DEFAULT_CFG_START, I2C_MEMADD_SIZE_16BIT,
                          (uint8_t *)vl53l1x_default_config,
                          sizeof(vl53l1x_default_config),
                          50U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_CONFIG);
    }

    /* Read configured interrupt polarity */
    uint8_t mux_ctrl = 0U;
    if (rd_byte(dev, VL53L1_GPIO_HV_MUX__CTRL, &mux_ctrl) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_CONFIG);
    }
    dev->int_polarity = ((mux_ctrl & 0x10U) == 0U) ? 1U : 0U;

    /* Complete initial dummy range cycle per ST ULD SensorInit */
    dev->initialized = true;
    t0 = HAL_GetTick();
    bool ready = false;
    while ((HAL_GetTick() - t0) < 250U) {
        if (VL53L1X_CheckForDataReady(dev, &ready) == HAL_OK && ready) {
            break;
        }
        HAL_Delay(2U);
    }
    (void)VL53L1X_ClearInterrupt(dev);
    (void)VL53L1X_StopRanging(dev);

    /* Lock VHV loop bound & start from previous temp per ST ULD SensorInit */
    if (wr_byte(dev, VL53L1_VHV_CONFIG__TIMEOUT_LOOP_BOUND, 0x09U) != HAL_OK ||
        wr_byte(dev, VL53L1_VHV_CONFIG__INIT, 0x00U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_CONFIG);
    }

    /* Ensure Long mode uses >= 33 ms timing budget and IMP >= TB + 5 ms */
    uint32_t eff_tb_ms = (uint32_t)timing_budget_ms;
    if (mode == VL53L1X_DIST_LONG && eff_tb_ms < 33U) {
        eff_tb_ms = 33U;
    }

    /* Apply user distance mode, timing budget, and intermeasurement period */
    if (set_distance_mode(dev, mode) != HAL_OK ||
        set_timing_budget(dev, mode, timing_budget_ms) != HAL_OK ||
        set_intermeasurement_ms(dev, eff_tb_ms + 5U) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_CONFIG);
    }

    (void)VL53L1X_ClearInterrupt(dev);
    if (VL53L1X_StartRanging(dev) != HAL_OK) {
        return fail_init(dev, VL53L1X_ERR_START);
    }

    dev->last_error = VL53L1X_ERR_NONE;
    dev->i2c_error_code = 0U;
    return HAL_OK;
}

#endif /* HAL_I2C_MODULE_ENABLED */
