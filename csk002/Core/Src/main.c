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
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ssd1306.h"
#include "display.h"
#include "bode.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  MODE_SIGNAL = 0,  /* External signal frequency/Vpp/waveform page */
  MODE_FILTER = 1   /* External filter response measurement page */
} AppMode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static AppMode_t g_mode = MODE_FILTER;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint8_t KEY0_Scan_Click(void);
static void APP_SwitchMode(AppMode_t mode);
static void APP_InitModules(void);
static void APP_HandleKey(void);
static void APP_ProcessSignalMeasurement(void);
static void APP_ServiceFilterMeasurement(uint8_t sample_ready);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Main loop sequence:
 * 1) KEY0 toggles between external signal mode and filter measurement mode.
 * 2) ADC_ProcessIfReady() consumes one ready DMA half-frame.
 * 3) Signal mode displays frequency/Vpp/waveform.
 * 4) Filter mode sweeps DAC, exports serial DATA rows, and displays results.
 */
static uint8_t KEY0_Scan_Click(void)
{
  static GPIO_PinState last = GPIO_PIN_SET;
  static uint32_t last_tick = 0U;

  GPIO_PinState now = HAL_GPIO_ReadPin(KEY0_GPIO_Port, KEY0_Pin);

  if ((last == GPIO_PIN_SET) && (now == GPIO_PIN_RESET))
  {
    if ((HAL_GetTick() - last_tick) > 20U)
    {
      last_tick = HAL_GetTick();
      last = now;
      return 1U;
    }
  }

  last = now;
  return 0U;
}

static void APP_SwitchMode(AppMode_t mode)
{
  g_mode = mode;

  if (g_mode == MODE_SIGNAL)
  {
    DAC_Wavegen_Stop();
    ADC_RestartForSignalMode();
    ADC_SetDebugEnabled(1U);
    ADC_SetAutoGearEnabled(1U);

    OLED_Clear();
    OLED_ShowString(0, 0,  "Wave:Init");
    OLED_ShowString(0, 16, "Freq:0.0Hz");
    OLED_ShowString(0, 32, "Vpp:0.000V");
    OLED_Refresh();
  }
  else
  {
    DAC_Wavegen_Start();
    ADC_SetDebugEnabled(0U);
    ADC_SetAutoGearEnabled(0U);
    DISPLAY_InitBodePage();
  }
}

static void APP_InitModules(void)
{
  ADC_Measurement_Start();
  TIM2_IC_Start();
  APP_SwitchMode(MODE_FILTER);
}

static void APP_HandleKey(void)
{
  if (KEY0_Scan_Click())
  {
    if (g_mode == MODE_FILTER)
    {
      APP_SwitchMode(MODE_SIGNAL);
    }
    else
    {
      APP_SwitchMode(MODE_FILTER);
    }
  }
}

static void APP_ProcessSignalMeasurement(void)
{
  global_freq = freq_final;
  DISPLAY_TryRefreshResultUI(HAL_GetTick(), global_freq, global_vpp, global_wave_name,
                             ext_freq_valid, ext_vpp_valid, ext_wave_valid);
}

static void APP_ServiceFilterMeasurement(uint8_t sample_ready)
{
  uint32_t now = HAL_GetTick();
  BODE_Service(now, sample_ready, global_vpp);
  DISPLAY_TryRefreshBode(now);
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
  MX_DMA_Init();
  MX_DAC_Init();
  MX_TIM6_Init();
  MX_ADC1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

  APP_InitModules();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    APP_HandleKey();

    uint8_t sample_ready = ADC_ProcessIfReady();

    if (g_mode == MODE_FILTER)
    {
      APP_ServiceFilterMeasurement(sample_ready);
    }
    else if (sample_ready)
    {
      APP_ProcessSignalMeasurement();
    }
  }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
