/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pmw3901.h"
#include "vl53l1x.h"
#include "flow_fusion.h"
#if __has_include("usbd_cdc_if.h")
#include "usbd_cdc_if.h"
#define HAS_USB_CDC 1
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

/* USER CODE BEGIN PV */
#ifdef HAL_SPI_MODULE_ENABLED
static PMW3901_HandleTypeDef g_pmw;
#endif
#ifdef HAL_I2C_MODULE_ENABLED
static VL53L1X_HandleTypeDef g_tof;
#endif
static FlowFusion_Handle     g_fusion;
static bool                  g_pmw_ok = false;
static bool                  g_tof_ok = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static bool cdc_send_str(const char *str)
{
#ifdef HAS_USB_CDC
  static char s_cdc_tx_buf[256];
  size_t raw_len = strlen(str);
  if (raw_len == 0U || raw_len >= sizeof(s_cdc_tx_buf))
  {
    return false;
  }

  uint32_t t0 = HAL_GetTick();
  while (CDC_IsTxBusy_FS())
  {
    if ((HAL_GetTick() - t0) >= 5U)
    {
      return false;
    }
  }

  memcpy(s_cdc_tx_buf, str, raw_len);
  uint16_t len = (uint16_t)raw_len;
  uint8_t st;
  while ((st = CDC_Transmit_FS((uint8_t *)s_cdc_tx_buf, len)) == USBD_BUSY)
  {
    if ((HAL_GetTick() - t0) >= 5U)
    {
      return false;
    }
  }
  return (st == USBD_OK);
#else
  (void)str;
  return false;
#endif
}

static bool is_test_mode_active(void)
{
#ifdef HAS_USB_CDC
  return (CDC_GetStreamMode_FS() == CDC_STREAM_MODE_TEST);
#else
  return false;
#endif
}

static void fmt_fixed3(char *buf, size_t sz, float val)
{
  if (!isfinite(val))
  {
    val = 0.0f;
  }
  int32_t milli = (int32_t)((val >= 0.0f) ? (val * 1000.0f + 0.5f) : (val * 1000.0f - 0.5f));
  const char *sign = (milli < 0) ? "-" : "";
  uint32_t abs_m = (uint32_t)((milli < 0) ? -milli : milli);
  snprintf(buf, sz, "%s%lu.%03lu", sign, (unsigned long)(abs_m / 1000U), (unsigned long)(abs_m % 1000U));
}

static void I2C1_RecoverBus(void)
{
#ifdef HAL_I2C_MODULE_ENABLED
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  (void)HAL_I2C_DeInit(&hi2c1);

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* Clock SCL up to 9 times if SDA is held low by a stalled slave */
  for (uint8_t i = 0U; i < 9U; i++)
  {
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
    {
      break;
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    PMW3901_DelayUs(5U);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    PMW3901_DelayUs(5U);
  }

  /* Generate STOP condition: SDA low -> SCL high -> SDA high */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
  PMW3901_DelayUs(5U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  PMW3901_DelayUs(5U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  PMW3901_DelayUs(5U);

  __HAL_RCC_I2C1_FORCE_RESET();
  HAL_Delay(1U);
  __HAL_RCC_I2C1_RELEASE_RESET();

  MX_I2C1_Init();
#endif
}

static void send_status_packet(uint32_t pmw_age_ms, uint32_t tof_age_ms,
                               uint32_t pmw_rx_cnt, uint32_t tof_rx_cnt)
{
  char msg[224];
  uint8_t pmw_id = 0U;
  uint16_t tof_id = 0U;
  uint8_t tof_err = 0U;
  uint32_t i2c_err = 0U;
#ifdef HAL_SPI_MODULE_ENABLED
  pmw_id = g_pmw.product_id;
#endif
#ifdef HAL_I2C_MODULE_ENABLED
  tof_id = g_tof.model_id;
  tof_err = (uint8_t)g_tof.last_error;
  i2c_err = g_tof.i2c_error_code;
#endif
  snprintf(msg, sizeof(msg),
           "$STATUS,pmw=%d,tof=%d,pmw_id=0x%02X,tof_id=0x%04X,pmw_age=%lu,tof_age=%lu,pmw_rx=%lu,tof_rx=%lu,tof_err=%u,i2c_err=0x%02lX\r\n",
           g_pmw_ok ? 1 : 0, g_tof_ok ? 1 : 0, pmw_id, tof_id,
           (unsigned long)pmw_age_ms, (unsigned long)tof_age_ms,
           (unsigned long)pmw_rx_cnt, (unsigned long)tof_rx_cnt,
           (unsigned)tof_err, (unsigned long)i2c_err);
  cdc_send_str(msg);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(250U);

#ifdef HAL_SPI_MODULE_ENABLED
  PMW3901_DelayUsInit();
  g_pmw_ok = (PMW3901_Init(&g_pmw, &hspi1, PMW_CS_GPIO_Port, PMW_CS_Pin) == HAL_OK);
#endif
#ifdef HAL_I2C_MODULE_ENABLED
  I2C1_RecoverBus();
  g_tof_ok = (VL53L1X_Init(&g_tof, &hi2c1, VL53L1X_DIST_LONG, VL53L1X_TB_50MS) == HAL_OK);
#endif

  FlowFusion_Config fusion_cfg;
  FlowFusion_DefaultConfig(&fusion_cfg);
  FlowFusion_Init(&g_fusion, &fusion_cfg);

  uint32_t last_loop_ms   = HAL_GetTick();
  uint32_t last_tx_ms     = last_loop_ms;
  uint32_t last_status_ms = last_loop_ms;
  uint32_t last_reinit_ms = last_loop_ms;
  uint32_t last_pmw_rx_ms = last_loop_ms;
  uint32_t last_tof_rx_ms = last_loop_ms;
  uint32_t last_cycles    = DWT->CYCCNT;

  uint32_t pmw_rx_count      = 0U;
  uint32_t tof_rx_count      = 0U;
  uint16_t latest_tof_mm     = 0U;
  uint8_t  latest_tof_status = 255U;
  bool     tof_new_pending   = false;
  int32_t  acc_dx            = 0;
  int32_t  acc_dy            = 0;
  bool     prev_pmw_ok       = g_pmw_ok;
  bool     prev_tof_ok       = g_tof_ok;
  bool     prev_test_mode    = is_test_mode_active();
  if (prev_test_mode)
  {
    send_status_packet(g_pmw_ok ? 0U : 99999U, g_tof_ok ? 0U : 99999U, 0U, 0U);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now_ms = HAL_GetTick();

    if ((now_ms - last_loop_ms) >= 10U)
    {
      uint32_t now_cycles = DWT->CYCCNT;
      float dt_s;
      if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U && SystemCoreClock > 0U)
      {
        dt_s = (float)(now_cycles - last_cycles) / (float)SystemCoreClock;
      }
      else
      {
        dt_s = (float)(now_ms - last_loop_ms) * 0.001f;
      }
      last_cycles  = now_cycles;
      last_loop_ms = now_ms;

#ifdef HAL_I2C_MODULE_ENABLED
      if (g_tof_ok)
      {
        bool tof_ready = false;
        if (VL53L1X_CheckForDataReady(&g_tof, &tof_ready) == HAL_OK)
        {
          if (tof_ready)
          {
            VL53L1X_Result tof_res;
            if (VL53L1X_ReadResult(&g_tof, &tof_res) == HAL_OK)
            {
              latest_tof_mm     = tof_res.distance_mm;
              latest_tof_status = tof_res.range_status;
              tof_new_pending   = true;
              last_tof_rx_ms    = now_ms;
              tof_rx_count++;
            }
            else
            {
              g_tof_ok = false;
              g_tof.initialized = false;
            }
          }
          else if ((now_ms - last_tof_rx_ms) > 400U)
          {
            /* Recover from missed interrupt or stalled ranging cycle */
            (void)VL53L1X_ClearInterrupt(&g_tof);
            (void)VL53L1X_StartRanging(&g_tof);
            if ((now_ms - last_tof_rx_ms) > 1500U)
            {
              g_tof_ok = false;
              g_tof.initialized = false;
              g_tof.last_error = VL53L1X_ERR_DATA_TIMEOUT;
            }
          }
        }
        else
        {
          g_tof_ok = false;
          g_tof.initialized = false;
        }
      }
#endif

      int16_t  dx      = 0;
      int16_t  dy      = 0;
      uint8_t  squal   = 0U;
      uint16_t shutter = 0U;
      bool     flow_ok = false;

#ifdef HAL_SPI_MODULE_ENABLED
      if (g_pmw_ok)
      {
        PMW3901_MotionData flow_res;
        if (PMW3901_ReadMotionBurst(&g_pmw, &flow_res) == HAL_OK)
        {
          dx      = flow_res.delta_x;
          dy      = flow_res.delta_y;
          squal   = flow_res.squal;
          shutter = flow_res.shutter;
          flow_ok = true;
          last_pmw_rx_ms = now_ms;
          pmw_rx_count++;
        }
        else
        {
          g_pmw_ok = false;
          g_pmw.initialized = false;
          g_pmw.product_id = 0U;
        }
      }
#endif

      bool test_mode = is_test_mode_active();
      FlowFusion_Output fout;
      float z_fused_m = 0.0f;
      if (test_mode)
      {
        FlowFusion_Input fin = {
          .delta_x        = dx,
          .delta_y        = dy,
          .squal          = squal,
          .shutter        = shutter,
          .flow_valid     = flow_ok,
          .tof_mm         = latest_tof_mm,
          .tof_status     = latest_tof_status,
          .tof_new_sample = tof_new_pending
        };
        FlowFusion_Update(&g_fusion, &fin, dt_s, &fout);
        z_fused_m = fout.z_fused_m;
      }
      else
      {
        z_fused_m = FlowFusion_UpdateZ(&g_fusion, latest_tof_mm, latest_tof_status, tof_new_pending, dt_s);
      }
      tof_new_pending = false;

      acc_dx += dx;
      acc_dy += dy;

      if ((now_ms - last_tx_ms) >= 20U)
      {
        last_tx_ms = now_ms;
        char sz[16];
        fmt_fixed3(sz, sizeof(sz), z_fused_m);

        if (test_mode)
        {
          char svx[16], svy[16], svz[16], spx[16], spy[16];
          fmt_fixed3(svx, sizeof(svx), fout.vx_fused_mps);
          fmt_fixed3(svy, sizeof(svy), fout.vy_fused_mps);
          fmt_fixed3(svz, sizeof(svz), fout.vz_mps);
          fmt_fixed3(spx, sizeof(spx), fout.px_m);
          fmt_fixed3(spy, sizeof(spy), fout.py_m);

          char line[160];
          snprintf(line, sizeof(line),
                   "$FLOW,%lu,%ld,%ld,%u,%u,%u,%u,%s,%s,%s,%s,%s,%s,%u\r\n",
                   (unsigned long)now_ms,
                   (long)acc_dx, (long)acc_dy,
                   (unsigned)squal, (unsigned)shutter,
                   (unsigned)latest_tof_mm, (unsigned)latest_tof_status,
                   sz, svx, svy, svz, spx, spy,
                   (unsigned)fout.quality_pct);
          if (cdc_send_str(line))
          {
            acc_dx = 0;
            acc_dy = 0;
          }
        }
        else
        {
          char line[96];
          snprintf(line, sizeof(line),
                   "{\"t\":%lu,\"fx\":%ld,\"fy\":%ld,\"h\":%s}\n",
                   (unsigned long)now_ms,
                   (long)acc_dx, (long)acc_dy, sz);
          (void)cdc_send_str(line);
          acc_dx = 0;
          acc_dy = 0;
        }
      }
    }

    bool test_mode_now = is_test_mode_active();
    bool entered_test_mode = test_mode_now && !prev_test_mode;
    prev_test_mode = test_mode_now;

    bool status_changed = (g_pmw_ok != prev_pmw_ok) || (g_tof_ok != prev_tof_ok);
    if (entered_test_mode || status_changed || (now_ms - last_status_ms) >= 500U)
    {
      last_status_ms = now_ms;
#ifdef HAL_SPI_MODULE_ENABLED
      if (g_pmw_ok)
      {
        uint8_t pid = 0U;
        uint8_t inv_id = 0U;
        if (PMW3901_ReadReg(&g_pmw, PMW3901_REG_PRODUCT_ID, &pid) != HAL_OK ||
            PMW3901_ReadReg(&g_pmw, PMW3901_REG_INV_PRODUCT_ID, &inv_id) != HAL_OK ||
            pid != PMW3901_PRODUCT_ID_VAL ||
            inv_id != PMW3901_INV_PRODUCT_ID_VAL)
        {
          g_pmw.product_id = pid;
          g_pmw.inv_product_id = inv_id;
          g_pmw.initialized = false;
          g_pmw_ok = false;
        }
      }
#endif
      if ((now_ms - last_reinit_ms) >= 2000U)
      {
        last_reinit_ms = now_ms;
#ifdef HAL_SPI_MODULE_ENABLED
        if (!g_pmw_ok)
        {
          g_pmw_ok = (PMW3901_Init(&g_pmw, &hspi1, PMW_CS_GPIO_Port, PMW_CS_Pin) == HAL_OK);
          if (g_pmw_ok)
          {
            last_pmw_rx_ms = HAL_GetTick();
          }
        }
#endif
#ifdef HAL_I2C_MODULE_ENABLED
        if (!g_tof_ok)
        {
          I2C1_RecoverBus();
          g_tof_ok = (VL53L1X_Init(&g_tof, &hi2c1, VL53L1X_DIST_LONG, VL53L1X_TB_50MS) == HAL_OK);
          if (g_tof_ok)
          {
            last_tof_rx_ms = HAL_GetTick();
          }
        }
#endif
      }
      prev_pmw_ok = g_pmw_ok;
      prev_tof_ok = g_tof_ok;
      if (test_mode_now)
      {
        uint32_t tx_now_ms = HAL_GetTick();
        uint32_t pmw_age_ms = (pmw_rx_count > 0U && tx_now_ms >= last_pmw_rx_ms)
                              ? (tx_now_ms - last_pmw_rx_ms)
                              : 99999U;
        uint32_t tof_age_ms = (tof_rx_count > 0U && tx_now_ms >= last_tof_rx_ms)
                              ? (tx_now_ms - last_tof_rx_ms)
                              : 99999U;
        send_status_packet(pmw_age_ms, tof_age_ms, pmw_rx_count, tof_rx_count);
      }
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */
  if (hi2c1.Init.ClockSpeed != 100000U)
  {
    hi2c1.Init.ClockSpeed = 100000U;
    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
      Error_Handler();
    }
  }
  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PMW_CS_GPIO_Port, PMW_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : PMW_CS_Pin */
  GPIO_InitStruct.Pin = PMW_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(PMW_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
