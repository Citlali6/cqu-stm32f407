#ifndef __SSD1306_H
#define __SSD1306_H

#include "main.h"
#include "i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OLED_WIDTH              128
#define OLED_HEIGHT             64
#define OLED_I2C_ADDR           (0x3C << 1)   /* 不亮可改成 (0x3D << 1) */
#define OLED_TIMEOUT_MS         2

typedef enum
{
    OLED_COLOR_BLACK = 0,
    OLED_COLOR_WHITE = 1
} OLED_Color_t;

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Fill(OLED_Color_t color);
void OLED_Refresh(void);

void OLED_DrawPixel(uint8_t x, uint8_t y, OLED_Color_t color);
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, OLED_Color_t color);
void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t len, OLED_Color_t color);
void OLED_DrawVLine(uint8_t x, uint8_t y, uint8_t len, OLED_Color_t color);
void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color);

void OLED_ShowChar(uint8_t x, uint8_t y, char ch);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str);

#ifdef __cplusplus
}
#endif

#endif /* __SSD1306_H */
