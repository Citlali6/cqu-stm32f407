/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dac.c
  * @brief   This file provides code for the configuration
  *          of the DAC instances.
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
#include "dac.h"

/* USER CODE BEGIN 0 */
#include "tim.h"
#include <math.h>

/* DAC module flow:
 * 1) DAC_Wavegen_Start(): generate LUT and start TIM6-triggered DAC DMA.
 * 2) DAC_Wavegen_Stop(): stop PA5 sweep output for external-signal mode.
 * 3) DAC_UpdateFrequency_Adaptive(): change LUT size and TIM6 ARR by target frequency.
 */

#define FREQ_THRESHOLD_LOW   500U
#define FREQ_THRESHOLD_MID   2000U
#define POINTS_HIGH          200U
#define POINTS_MID           100U
#define POINTS_LOW           50U
#define DAC_TIMER_CLOCK_HZ   84000000UL
#define DAC_TWO_PI           6.28318530718f

uint16_t sine_points_current = POINTS_HIGH;
static uint32_t sine_wave[POINTS_HIGH];
static uint32_t sine_wave_dma_rotated[POINTS_HIGH];
static float dac_actual_frequency_hz = 0.0f;
static uint8_t dac_wavegen_running = 0U;
extern DMA_HandleTypeDef hdma_dac2;

static void DAC_UpdateActualFrequency(uint32_t arr_value, uint16_t points)
{
  if ((arr_value == 0xFFFFFFFFUL) || (points == 0U)) {
    dac_actual_frequency_hz = 0.0f;
    return;
  }

  uint32_t psc_value = TIM6->PSC;
  dac_actual_frequency_hz = (float)DAC_TIMER_CLOCK_HZ /
                            (((float)psc_value + 1.0f) *
                             ((float)arr_value + 1.0f) *
                             (float)points);
}

static void Regenerate_SineWave(uint16_t points)
{
  const float two_pi = 6.28318530718f;
  for (uint16_t i = 0; i < points; i++) {
    float sin_val = sinf(two_pi * (float)i / (float)points);
    uint16_t val = (uint16_t)(1923.0f + 1799.0f * sin_val);
    sine_wave[i] = (uint32_t)val;
  }
  for (uint16_t i = 0; i < points; i++) {
    sine_wave_dma_rotated[i] = sine_wave[(uint16_t)((i + 1U) % points)];
  }
}

static void Reconfig_DAC_DMA(uint16_t points)
{
  if (dac_wavegen_running == 0U) {
    return;
  }

  HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);
  HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2, (uint32_t *)sine_wave, points, DAC_ALIGN_12B_R);
}

static uint16_t Get_Points_For_Frequency(uint32_t freq)
{
  if (freq <= FREQ_THRESHOLD_LOW) {
    return POINTS_HIGH;
  } else if (freq <= FREQ_THRESHOLD_MID) {
    return POINTS_MID;
  }
  return POINTS_LOW;
}

/* Start/stop isolate filter-sweep output from external-signal mode. */
void DAC_Wavegen_Start(void)
{
  sine_points_current = POINTS_HIGH;
  Regenerate_SineWave(sine_points_current);
  HAL_TIM_Base_Start(&htim6);
  HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2, (uint32_t *)sine_wave, sine_points_current, DAC_ALIGN_12B_R);
  dac_wavegen_running = 1U;
  DAC_UpdateActualFrequency(TIM6->ARR, sine_points_current);
}

void DAC_Wavegen_Stop(void)
{
  HAL_TIM_Base_Stop(&htim6);
  HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);
  dac_wavegen_running = 0U;
  dac_actual_frequency_hz = 0.0f;
}

void DAC_UpdateFrequency_Adaptive(uint32_t freq)
{
  uint16_t new_points = Get_Points_For_Frequency(freq);
  if (new_points != sine_points_current) {
    sine_points_current = new_points;
    Regenerate_SineWave(sine_points_current);
    Reconfig_DAC_DMA(sine_points_current);
  }

  uint32_t arr_value = (84000000UL / (freq * sine_points_current)) - 1UL;
  if (arr_value > 0xFFFFUL) arr_value = 0xFFFFUL;
  if (arr_value < 1UL) arr_value = 1UL;

  HAL_TIM_Base_Stop(&htim6);
  __HAL_TIM_SET_AUTORELOAD(&htim6, arr_value);
  TIM6->EGR = TIM_EGR_UG;
  DAC_UpdateActualFrequency(arr_value, sine_points_current);
  if (dac_wavegen_running != 0U) {
    HAL_TIM_Base_Start(&htim6);
  }
}

float DAC_GetActualFrequencyHz(void)
{
  return dac_actual_frequency_hz;
}

void DAC_PreparePhaseSynchronizedStart(void)
{
  if ((dac_wavegen_running == 0U) || (sine_points_current == 0U)) {
    return;
  }

  HAL_TIM_Base_Stop(&htim6);
  HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_2);

  CLEAR_BIT(hdac.Instance->CR, DAC_CR_TEN2);
  HAL_DAC_SetValue(&hdac, DAC_CHANNEL_2, DAC_ALIGN_12B_R, sine_wave[0]);
  HAL_DAC_Start(&hdac, DAC_CHANNEL_2);

  HAL_DAC_Start_DMA(&hdac, DAC_CHANNEL_2,
                    (uint32_t *)sine_wave_dma_rotated,
                    sine_points_current,
                    DAC_ALIGN_12B_R);
  SET_BIT(hdac.Instance->CR, DAC_CR_TEN2);

  __HAL_TIM_SET_COUNTER(&htim6, __HAL_TIM_GET_AUTORELOAD(&htim6));
  __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);
}

void DAC_StartPhaseSynchronizedTimer(void)
{
  if (dac_wavegen_running == 0U) {
    return;
  }

  SET_BIT(htim6.Instance->CR1, TIM_CR1_CEN);
}

float DAC_GetPhaseReferenceOffsetRadians(void)
{
  if (sine_points_current == 0U) {
    return 0.0f;
  }

  return -DAC_TWO_PI * 0.5f / (float)sine_points_current;
}

/* Return the approximate current phase of the TIM6/DMA-driven DAC waveform.
 * The ADC module uses this only to establish the phase origin at a sweep point;
 * subsequent samples advance by deterministic sample count.
 */
float DAC_GetPhaseRadians(void)
{
  if ((dac_wavegen_running == 0U) || (sine_points_current == 0U) ||
      (hdma_dac2.Instance == NULL)) {
    return 0.0f;
  }

  uint32_t remaining = hdma_dac2.Instance->NDTR;
  uint32_t points = (uint32_t)sine_points_current;
  uint32_t next_index = (remaining <= points) ? ((points - remaining) % points) : 0U;
  uint32_t last_index = (next_index + points - 1U) % points;

  uint32_t arr = TIM6->ARR;
  float fraction = 0.0f;
  if (arr > 0U) {
    fraction = (float)TIM6->CNT / ((float)arr + 1.0f);
    if (fraction < 0.0f) fraction = 0.0f;
    if (fraction > 1.0f) fraction = 1.0f;
  }

  return DAC_TWO_PI * (((float)last_index + fraction) / (float)points);
}

/* USER CODE END 0 */

DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac2;

/* DAC init function */
void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T6_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

void HAL_DAC_MspInit(DAC_HandleTypeDef* dacHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(dacHandle->Instance==DAC)
  {
  /* USER CODE BEGIN DAC_MspInit 0 */

  /* USER CODE END DAC_MspInit 0 */
    /* DAC clock enable */
    __HAL_RCC_DAC_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**DAC GPIO Configuration
    PA5     ------> DAC_OUT2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* DAC DMA Init */
    /* DAC2 Init */
    hdma_dac2.Instance = DMA1_Stream6;
    hdma_dac2.Init.Channel = DMA_CHANNEL_7;
    hdma_dac2.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_dac2.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_dac2.Init.MemInc = DMA_MINC_ENABLE;
    hdma_dac2.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_dac2.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_dac2.Init.Mode = DMA_CIRCULAR;
    hdma_dac2.Init.Priority = DMA_PRIORITY_LOW;
    hdma_dac2.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_dac2) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(dacHandle,DMA_Handle2,hdma_dac2);

    /* DAC interrupt Init */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  /* USER CODE BEGIN DAC_MspInit 1 */

  /* USER CODE END DAC_MspInit 1 */
  }
}

void HAL_DAC_MspDeInit(DAC_HandleTypeDef* dacHandle)
{

  if(dacHandle->Instance==DAC)
  {
  /* USER CODE BEGIN DAC_MspDeInit 0 */

  /* USER CODE END DAC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_DAC_CLK_DISABLE();

    /**DAC GPIO Configuration
    PA5     ------> DAC_OUT2
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5);

    /* DAC DMA DeInit */
    HAL_DMA_DeInit(dacHandle->DMA_Handle2);

    /* DAC interrupt Deinit */
  /* USER CODE BEGIN DAC:TIM6_DAC_IRQn disable */
    /**
    * Uncomment the line below to disable the "TIM6_DAC_IRQn" interrupt
    * Be aware, disabling shared interrupt may affect other IPs
    */
    /* HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn); */
  /* USER CODE END DAC:TIM6_DAC_IRQn disable */

  /* USER CODE BEGIN DAC_MspDeInit 1 */

  /* USER CODE END DAC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
