/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim2;

extern TIM_HandleTypeDef htim3;

extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_TIM2_Init(void);
void MX_TIM3_Init(void);
void MX_TIM6_Init(void);

/* USER CODE BEGIN Prototypes */
extern uint32_t last_freq_update_tick;
extern uint8_t  sweep_dir;
extern uint32_t target_freq;

extern volatile uint32_t tim2_ic_freq_hz;
extern volatile uint8_t  tim2_ic_valid;

void TIM_SweepStep_Update(void);
void TIM_SetSweepModeFast(void);
void TIM_SetSweepModeSlow(void);
void TIM_ResetSweep(void);

void TIM2_IC_Start(void);
uint32_t TIM2_IC_GetFreqHz(void);
uint8_t TIM2_IC_IsValid(void);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */

