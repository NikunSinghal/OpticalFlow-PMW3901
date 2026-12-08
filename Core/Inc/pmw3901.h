/**
 * @file    pmw3901.h
 * @brief   SPI driver for PixArt PMW3901MB optical flow sensor (LiteWing Positioning Module).
 */

#ifndef PMW3901_H
#define PMW3901_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef HAL_SPI_MODULE_ENABLED

#define PMW3901_REG_PRODUCT_ID          0x00U
#define PMW3901_REG_REVISION_ID         0x01U
#define PMW3901_REG_MOTION              0x02U
#define PMW3901_REG_DELTA_X_L           0x03U
#define PMW3901_REG_DELTA_X_H           0x04U
#define PMW3901_REG_DELTA_Y_L           0x05U
#define PMW3901_REG_DELTA_Y_H           0x06U
#define PMW3901_REG_SQUAL               0x07U
#define PMW3901_REG_RAW_DATA_SUM        0x08U
#define PMW3901_REG_MAX_RAW_DATA        0x09U
#define PMW3901_REG_MIN_RAW_DATA        0x0AU
#define PMW3901_REG_SHUTTER_UPPER       0x0BU
#define PMW3901_REG_SHUTTER_LOWER       0x0CU
#define PMW3901_REG_MOTION_BURST        0x16U
#define PMW3901_REG_POWER_UP_RESET      0x3AU
#define PMW3901_REG_SHUTDOWN            0x3BU
#define PMW3901_REG_INV_PRODUCT_ID      0x5FU

#define PMW3901_PRODUCT_ID_VAL          0x49U
#define PMW3901_INV_PRODUCT_ID_VAL      0xB6U
#define PMW3901_BURST_LEN               12U

typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *cs_port;
    uint16_t           cs_pin;
    uint8_t            product_id;
    uint8_t            revision_id;
    uint8_t            inv_product_id;
    bool               initialized;
} PMW3901_HandleTypeDef;

typedef struct {
    uint8_t  motion;
    uint8_t  observation;
    int16_t  delta_x;
    int16_t  delta_y;
    uint8_t  squal;
    uint8_t  raw_sum;
    uint8_t  max_raw;
    uint8_t  min_raw;
    uint16_t shutter;
    bool     motion_detected;
} PMW3901_MotionData;

/**
 * @brief Initialize DWT cycle counter for accurate microsecond delays.
 */
void PMW3901_DelayUsInit(void);

/**
 * @brief Busy-wait delay in microseconds (uses DWT->CYCCNT when available).
 */
void PMW3901_DelayUs(uint32_t us);

/**
 * @brief Initialize PMW3901MB optical flow sensor over SPI (Mode 3, <= 2 MHz).
 * @return HAL_OK if Product ID (0x49) and Inverse ID (0xB6) match and init succeeds.
 */
HAL_StatusTypeDef PMW3901_Init(PMW3901_HandleTypeDef *dev,
                               SPI_HandleTypeDef *hspi,
                               GPIO_TypeDef *cs_port,
                               uint16_t cs_pin);

/**
 * @brief Read a single 8-bit register from PMW3901MB.
 */
HAL_StatusTypeDef PMW3901_ReadReg(PMW3901_HandleTypeDef *dev, uint8_t reg, uint8_t *val);

/**
 * @brief Write a single 8-bit register on PMW3901MB.
 */
HAL_StatusTypeDef PMW3901_WriteReg(PMW3901_HandleTypeDef *dev, uint8_t reg, uint8_t val);

/**
 * @brief Perform a 12-byte atomic motion burst read (register 0x16).
 */
HAL_StatusTypeDef PMW3901_ReadMotionBurst(PMW3901_HandleTypeDef *dev, PMW3901_MotionData *out);

#endif /* HAL_SPI_MODULE_ENABLED */

#ifdef __cplusplus
}
#endif

#endif /* PMW3901_H */
