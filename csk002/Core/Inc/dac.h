/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dac.h
  * @brief   This file contains all the function prototypes for
  *          the dac.c file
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
#ifndef __DAC_H__
#define __DAC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>

/* USER CODE END Includes */

extern DAC_HandleTypeDef hdac;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_DAC_Init(void);

/* USER CODE BEGIN Prototypes */
extern uint16_t sine_points_current;

/* PA5/DAC2 waveform source used by filter sweep mode. */
void DAC_Wavegen_Start(void);
void DAC_Wavegen_Stop(void);

/* Retunes the DAC waveform and reports the quantized real output frequency. */
void DAC_UpdateFrequency_Adaptive(uint32_t freq);
float DAC_GetActualFrequencyHz(void);

/* Current DAC phase reference, used by ADC synchronous phase detection. */
float DAC_GetPhaseRadians(void);

/* Deterministic phase start used by filter Bode phase measurement. */
void DAC_PreparePhaseSynchronizedStart(void);
void DAC_StartPhaseSynchronizedTimer(void);
float DAC_GetPhaseReferenceOffsetRadians(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __DAC_H__ */

