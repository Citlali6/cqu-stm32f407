/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    display.c
  * @brief   OLED page initialization and refresh scheduling.
  ******************************************************************************
  * @note    Call sequence:
  *          1) DISPLAY_InitBodePage() starts the filter measurement page
  *          2) DISPLAY_TryRefreshBode(HAL_GetTick()) refreshes filter results
  *          3) DISPLAY_TryRefreshResultUI(...) refreshes signal measurement
  ******************************************************************************
  */
/* USER CODE END Header */
#include "display.h"

#include "bode.h"
#include "ssd1306.h"
#include <stdio.h>

static uint32_t last_oled_update_tick = 0U;

void DISPLAY_InitBodePage(void)
{
  OLED_Init();
  BODE_Init();
  BODE_DrawPage();
  HAL_Delay(200);
}

void DISPLAY_TryRefreshBode(uint32_t now_tick)
{
  if ((now_tick - last_oled_update_tick) >= 200U) {
    last_oled_update_tick = now_tick;
    BODE_DrawPage();
  }
}

void DISPLAY_UpdateResultUI(float freq, float vpp, const char *wave_name,
                            uint8_t freq_valid, uint8_t vpp_valid,
                            uint8_t wave_valid)
{
  char line1[20];
  char line2[20];
  char line3[20];

  uint32_t freq_x10 = (uint32_t)(freq * 10.0f + 0.5f);
  uint32_t vpp_x1000 = (uint32_t)(vpp * 1000.0f + 0.5f);
  const char *display_wave = ((wave_name != NULL) && (wave_name[0] != '\0')) ?
                             wave_name : "Unknown";

  if ((wave_valid == 0U) && (display_wave[0] == '\0')) {
    display_wave = "Unknown";
  }

  snprintf(line1, sizeof(line1), "Wave:%s", display_wave);
  if (freq_valid != 0U) {
    snprintf(line2, sizeof(line2), "Freq:%lu.%1luHz", freq_x10 / 10U, freq_x10 % 10U);
  } else {
    snprintf(line2, sizeof(line2), "Freq:---Hz");
  }

  if (vpp_valid != 0U) {
    snprintf(line3, sizeof(line3), "Vpp:%lu.%03luV", vpp_x1000 / 1000U, vpp_x1000 % 1000U);
  } else {
    snprintf(line3, sizeof(line3), "Vpp:---V");
  }

  OLED_Clear();
  OLED_ShowString(0, 0, line1);
  OLED_ShowString(0, 16, line2);
  OLED_ShowString(0, 32, line3);
  OLED_Refresh();
}

void DISPLAY_TryRefreshResultUI(uint32_t now_tick, float freq, float vpp,
                                const char *wave_name, uint8_t freq_valid,
                                uint8_t vpp_valid, uint8_t wave_valid)
{
  if ((now_tick - last_oled_update_tick) >= 150U)
  {
    last_oled_update_tick = now_tick;
    DISPLAY_UpdateResultUI(freq, vpp, wave_name, freq_valid, vpp_valid, wave_valid);
  }
}
