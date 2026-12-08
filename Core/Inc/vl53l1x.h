/**
 * @file    vl53l1x.h
 * @brief   I2C driver for ST VL53L1X Time-of-Flight (ToF) sensor (LiteWing Positioning Module).
 */

#ifndef VL53L1X_H
#define VL53L1X_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef HAL_I2C_MODULE_ENABLED

#define VL53L1X_I2C_ADDR_7BIT           0x29U
#define VL53L1X_I2C_ADDR_8BIT           (VL53L1X_I2C_ADDR_7BIT << 1U)
#define VL53L1X_MODEL_ID_EXPECTED       0xEACC

/* Range status codes (ST ULD mapped) */
#define VL53L1X_STATUS_VALID            0U
#define VL53L1X_STATUS_SIGMA_FAIL       1U
#define VL53L1X_STATUS_SIGNAL_FAIL      2U
#define VL53L1X_STATUS_OUT_OF_BOUNDS    4U
#define VL53L1X_STATUS_WRAP_AROUND      7U
#define VL53L1X_STATUS_INVALID          255U

typedef enum {
    VL53L1X_DIST_SHORT = 1, /* Up to ~1.3 m, high ambient immunity */
    VL53L1X_DIST_LONG  = 2  /* Up to ~4.0 m */
} VL53L1X_DistanceMode;

typedef enum {
    VL53L1X_TB_20MS  = 20, /* Short distance mode only */
    VL53L1X_TB_33MS  = 33, /* Minimum valid for Long distance mode */
    VL53L1X_TB_50MS  = 50,
    VL53L1X_TB_100MS = 100
} VL53L1X_TimingBudgetMs;

typedef enum {
    VL53L1X_ERR_NONE = 0,
    VL53L1X_ERR_NOT_READY = 1,
    VL53L1X_ERR_RESET = 2,
    VL53L1X_ERR_BOOT_TIMEOUT = 3,
    VL53L1X_ERR_MODEL_ID = 4,
    VL53L1X_ERR_CONFIG = 5,
    VL53L1X_ERR_START = 6,
    VL53L1X_ERR_I2C_RUNTIME = 7,
    VL53L1X_ERR_DATA_TIMEOUT = 8
} VL53L1X_ErrorCode;

typedef struct {
    I2C_HandleTypeDef     *hi2c;
    uint16_t               dev_addr_8bit;
    uint16_t               model_id;
    uint8_t                int_polarity;
    VL53L1X_DistanceMode   distance_mode;
    VL53L1X_TimingBudgetMs timing_budget_ms;
    bool                   initialized;
    VL53L1X_ErrorCode      last_error;
    uint32_t               i2c_error_code;
} VL53L1X_HandleTypeDef;

typedef struct {
    uint16_t distance_mm;
    uint8_t  range_status;
    uint16_t ambient_kcps;
    uint16_t signal_kcps;
    bool     valid;
} VL53L1X_Result;

/**
 * @brief Initialize VL53L1X over I2C, verify Model ID (0xEACC), load default config,
 *        configure distance mode / timing budget, and start continuous ranging.
 */
HAL_StatusTypeDef VL53L1X_Init(VL53L1X_HandleTypeDef *dev,
                               I2C_HandleTypeDef *hi2c,
                               VL53L1X_DistanceMode mode,
                               VL53L1X_TimingBudgetMs timing_budget_ms);

/**
 * @brief Non-blocking check if a new ranging sample is ready.
 */
HAL_StatusTypeDef VL53L1X_CheckForDataReady(VL53L1X_HandleTypeDef *dev, bool *ready);

/**
 * @brief Read the latest measurement result and clear the interrupt for the next cycle.
 */
HAL_StatusTypeDef VL53L1X_ReadResult(VL53L1X_HandleTypeDef *dev, VL53L1X_Result *result);

/**
 * @brief Clear VL53L1X data-ready interrupt.
 */
HAL_StatusTypeDef VL53L1X_ClearInterrupt(VL53L1X_HandleTypeDef *dev);

/**
 * @brief Start continuous ranging.
 */
HAL_StatusTypeDef VL53L1X_StartRanging(VL53L1X_HandleTypeDef *dev);

/**
 * @brief Stop continuous ranging.
 */
HAL_StatusTypeDef VL53L1X_StopRanging(VL53L1X_HandleTypeDef *dev);

#endif /* HAL_I2C_MODULE_ENABLED */

#ifdef __cplusplus
}
#endif

#endif /* VL53L1X_H */
