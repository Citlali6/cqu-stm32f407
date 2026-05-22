/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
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
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
#include <stdint.h>

/* USER CODE END Includes */

extern ADC_HandleTypeDef hadc1;

/* USER CODE BEGIN Private defines */
#define ADC_BUF_SIZE 4096
#define VREF 3.3f

/* Frequency source selected for the final displayed frequency. */
typedef enum {
    FREQ_SOURCE_ADC = 0,         /* ADC zero-crossing estimate */
    FREQ_SOURCE_TIM2 = 1,        /* TIM2 input-capture estimate */
    FREQ_SOURCE_HYBRID = 2       /* ADC/TIM2 blended estimate */
} FreqSource_t;

/* ADC sampling-rate gear state. */
typedef struct {
    uint8_t current_gear;
    uint8_t pending_gear;
    uint8_t debounce_count;
    uint32_t gear_start_time;
    uint8_t gear_locked;
    float freq_hysteresis_high;
    float freq_hysteresis_low;
} GearState_t;

/* Waveform classification result. */
typedef struct {
    uint8_t wave_type;           /* 0=unknown, 1=square, 2=sine, 3=triangle */
    float K_factor;
    float flat_top_ratio;
    float slope_variance;
    float zero_cross_regularity;
    uint8_t confidence;          /* 0-100 */
} WaveformInfo_t;

/* USER CODE END Private defines */

void MX_ADC1_Init(void);

/* USER CODE BEGIN Prototypes */
extern uint16_t adc_buf[ADC_BUF_SIZE];
extern volatile uint8_t adc_cplt_flag;

/* Backward-compatible measurement outputs used by display/main code. */
extern float current_sample_rate;
extern uint8_t current_gear;
extern float global_freq;
extern float global_vpp;
extern float global_phase_deg;
extern float global_phase_quality;
extern uint8_t global_phase_valid;
extern const char *global_wave_name;
extern uint8_t high_freq_hint;
extern uint8_t ext_freq_valid;
extern uint8_t ext_vpp_valid;
extern uint8_t ext_wave_valid;
extern uint8_t ext_measure_limited;

/* Frequency estimates. */
extern float freq_adc;
extern float freq_tim2;
extern float freq_stable;
extern float freq_final;
extern FreqSource_t current_freq_source;

/* Measurement state exported for diagnostics. */
extern GearState_t gear_state;
extern WaveformInfo_t wave_info;

void ADC_Measurement_Start(void);
uint8_t ADC_ProcessIfReady(void);
void ADC_InitMeasurementSystem(void);
void ADC_SetDebugEnabled(uint8_t enabled);
void ADC_SetAutoGearEnabled(uint8_t enabled);
/* External signal mode may use the full automatic gear range. */
void ADC_SetSampleGearForFrequency(uint32_t freq_hz);

/* Filter sweep mode stays in low/100 kS/s gears for stable phase response. */
void ADC_SetFilterSweepSampleGearForFrequency(uint32_t freq_hz);

/* Re-sync ADC DMA/TIM3 phase tracking after each DAC sweep frequency change. */
void ADC_RestartForFilterSweepPoint(void);

/* Restore the regular ADC/TIM3/DMA pipeline when returning to signal mode. */
void ADC_RestartForSignalMode(void);
float ADC_GetStableFrequency(void);
float ADC_GetFinalFrequency(void);
FreqSource_t ADC_GetCurrentFreqSource(void);
uint8_t ADC_IsGearLocked(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
