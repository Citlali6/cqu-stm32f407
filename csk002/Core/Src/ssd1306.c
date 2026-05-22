#include "ssd1306.h"
#include "oled_font.h"
#include <string.h>

static uint8_t s_oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

static void OLED_WriteCommand(uint8_t cmd);
static void OLED_WriteData(const uint8_t *data, uint16_t size);
static void OLED_SetPos(uint8_t page, uint8_t column);

static void OLED_WriteCommand(uint8_t cmd)
{
    uint8_t packet[2];
    packet[0] = 0x00;
    packet[1] = cmd;
    HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, packet, sizeof(packet), OLED_TIMEOUT_MS);
}

static void OLED_WriteData(const uint8_t *data, uint16_t size)
{
    uint8_t packet[17];
    packet[0] = 0x40;

    while (size > 0U)
    {
        uint16_t chunk = (size > 16U) ? 16U : size;
        memcpy(&packet[1], data, chunk);
        HAL_I2C_Master_Transmit(&hi2c1, OLED_I2C_ADDR, packet, chunk + 1U, OLED_TIMEOUT_MS);
        data += chunk;
        size -= chunk;
    }
}

static void OLED_SetPos(uint8_t page, uint8_t column)
{
    OLED_WriteCommand(0xB0 + page);
    OLED_WriteCommand(0x00 + (column & 0x0F));
    OLED_WriteCommand(0x10 + ((column >> 4) & 0x0F));
}

void OLED_Init(void)
{
    HAL_Delay(100);

    OLED_WriteCommand(0xAE); /* display off */

    OLED_WriteCommand(0x20); /* Set Memory Addressing Mode */
    OLED_WriteCommand(0x02); /* Page addressing mode */

    OLED_WriteCommand(0xB0); /* Set Page Start Address for Page Addressing Mode */
    OLED_WriteCommand(0xC8); /* COM Output Scan Direction remapped */
    OLED_WriteCommand(0x00); /* low column */
    OLED_WriteCommand(0x10); /* high column */
    OLED_WriteCommand(0x40); /* start line = 0 */

    OLED_WriteCommand(0x81); /* contrast */
    OLED_WriteCommand(0x7F);

    OLED_WriteCommand(0xA1); /* segment remap */
    OLED_WriteCommand(0xA6); /* normal display */

    OLED_WriteCommand(0xA8); /* multiplex ratio */
    OLED_WriteCommand(0x3F); /* 1/64 duty */

    OLED_WriteCommand(0xA4); /* display follows RAM content */
    OLED_WriteCommand(0xD3); /* display offset */
    OLED_WriteCommand(0x00);

    OLED_WriteCommand(0xD5); /* display clock divide ratio/oscillator frequency */
    OLED_WriteCommand(0x80);

    OLED_WriteCommand(0xD9); /* pre-charge period */
    OLED_WriteCommand(0xF1);

    OLED_WriteCommand(0xDA); /* COM pins hardware configuration */
    OLED_WriteCommand(0x12);

    OLED_WriteCommand(0xDB); /* VCOMH deselect level */
    OLED_WriteCommand(0x20);

    OLED_WriteCommand(0x8D); /* charge pump */
    OLED_WriteCommand(0x14);

    OLED_WriteCommand(0xAF); /* display on */

    OLED_Clear();
    OLED_Refresh();
}

void OLED_Fill(OLED_Color_t color)
{
    memset(s_oled_buffer, (color == OLED_COLOR_WHITE) ? 0xFF : 0x00, sizeof(s_oled_buffer));
}

void OLED_Clear(void)
{
    OLED_Fill(OLED_COLOR_BLACK);
}

void OLED_Refresh(void)
{
    uint8_t page;
    for (page = 0; page < (OLED_HEIGHT / 8); page++)
    {
        OLED_SetPos(page, 0);
        OLED_WriteData(&s_oled_buffer[OLED_WIDTH * page], OLED_WIDTH);
    }
}

void OLED_DrawPixel(uint8_t x, uint8_t y, OLED_Color_t color)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT)
    {
        return;
    }

    if (color == OLED_COLOR_WHITE)
    {
        s_oled_buffer[x + (y / 8U) * OLED_WIDTH] |= (1U << (y % 8U));
    }
    else
    {
        s_oled_buffer[x + (y / 8U) * OLED_WIDTH] &= (uint8_t)~(1U << (y % 8U));
    }
}

void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t len, OLED_Color_t color)
{
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        OLED_DrawPixel((uint8_t)(x + i), y, color);
    }
}

void OLED_DrawVLine(uint8_t x, uint8_t y, uint8_t len, OLED_Color_t color)
{
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        OLED_DrawPixel(x, (uint8_t)(y + i), color);
    }
}

void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, OLED_Color_t color)
{
    int16_t dx = (x2 > x1) ? ((int16_t)x2 - (int16_t)x1) : ((int16_t)x1 - (int16_t)x2);
    int16_t sx = (x1 < x2) ? 1 : -1;
    int16_t dy = (y2 > y1) ? -((int16_t)y2 - (int16_t)y1) : -((int16_t)y1 - (int16_t)y2);
    int16_t sy = (y1 < y2) ? 1 : -1;
    int16_t err = dx + dy;
    int16_t e2;

    while (1)
    {
        OLED_DrawPixel(x1, y1, color);

        if (x1 == x2 && y1 == y2)
        {
            break;
        }

        e2 = (int16_t)(2 * err);

        if (e2 >= dy)
        {
            err += dy;
            x1 = (uint8_t)((int16_t)x1 + sx);
        }

        if (e2 <= dx)
        {
            err += dx;
            y1 = (uint8_t)((int16_t)y1 + sy);
        }
    }
}

void OLED_DrawRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, OLED_Color_t color)
{
    if (w == 0U || h == 0U)
    {
        return;
    }

    OLED_DrawHLine(x, y, w, color);
    OLED_DrawHLine(x, (uint8_t)(y + h - 1U), w, color);
    OLED_DrawVLine(x, y, h, color);
    OLED_DrawVLine((uint8_t)(x + w - 1U), y, h, color);
}

void OLED_ShowChar(uint8_t x, uint8_t y, char ch)
{
    uint8_t row;
    uint8_t col;
    uint8_t data;

    if ((x + OLED_FONT_WIDTH) > OLED_WIDTH || (y + OLED_FONT_HEIGHT) > OLED_HEIGHT)
    {
        return;
    }

    if ((ch < 32) || (ch > 126))
    {
        ch = '?';
    }

    for (row = 0; row < OLED_FONT_HEIGHT; row++)
    {
        data = OLED_Font8x16[(uint8_t)ch - 32U][row];
        for (col = 0; col < OLED_FONT_WIDTH; col++)
        {
            if (data & (uint8_t)(0x80U >> col))
            {
                OLED_DrawPixel((uint8_t)(x + col), (uint8_t)(y + row), OLED_COLOR_WHITE);
            }
            else
            {
                OLED_DrawPixel((uint8_t)(x + col), (uint8_t)(y + row), OLED_COLOR_BLACK);
            }
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *str)
{
    while ((*str != '\0') && (x <= (OLED_WIDTH - OLED_FONT_WIDTH)))
    {
        OLED_ShowChar(x, y, *str);
        x = (uint8_t)(x + OLED_FONT_WIDTH + OLED_FONT_SPACING);
        str++;
    }
}
