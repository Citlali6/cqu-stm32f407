/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    bode.h
  * @brief   Filter response sweep, serial export, and result interface.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __BODE_H__
#define __BODE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum {
  FILTER_TYPE_UNKNOWN = 0,
  FILTER_TYPE_LOWPASS,
  FILTER_TYPE_HIGHPASS,
  FILTER_TYPE_BANDPASS,
  FILTER_TYPE_BANDSTOP
} FilterType_t;

typedef struct {
  FilterType_t type;
  float cutoff_low_hz;
  float cutoff_high_hz;
  float bandwidth_hz;
  float center_hz;
  float peak_freq_hz;
  float peak_vpp;
  float min_gain_db;
  uint8_t valid;
  uint8_t complete;
  uint8_t pass;
  uint16_t point_index;
  uint16_t point_count;
} FilterResult_t;

void BODE_Init(void);
void BODE_Service(uint32_t now_tick, uint8_t sample_ready, float vpp);
void BODE_DrawPage(void);
const FilterResult_t *BODE_GetResult(void);
const char *BODE_FilterTypeName(FilterType_t type);

#ifdef __cplusplus
}
#endif

#endif /* __BODE_H__ */
