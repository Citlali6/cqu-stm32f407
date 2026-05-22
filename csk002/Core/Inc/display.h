/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    display.h
  * @brief   OLED display flow interface.
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void DISPLAY_InitBodePage(void);
void DISPLAY_TryRefreshBode(uint32_t now_tick);
void DISPLAY_UpdateResultUI(float freq, float vpp, const char *wave_name,
                            uint8_t freq_valid, uint8_t vpp_valid,
                            uint8_t wave_valid);
void DISPLAY_TryRefreshResultUI(uint32_t now_tick, float freq, float vpp,
                                const char *wave_name, uint8_t freq_valid,
                                uint8_t vpp_valid, uint8_t wave_valid);
#ifdef __cplusplus
}
#endif

#endif /* __DISPLAY_H__ */
