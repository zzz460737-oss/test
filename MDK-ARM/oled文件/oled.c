#include "oled.h"

#include "i2c.h"
#include "oled_font.h"
#include "stm32f1xx_hal.h"

#include <stdio.h>
#include <string.h>

#define OLED_WIDTH                 128U
#define OLED_PAGE_COUNT            8U
#define OLED_APP_TEXT_LEN          16U
#define OLED_APP_ROW_PAGES         2U
#define OLED_VALUE_WIDTH_SHORT     48U
#define OLED_VALUE_WIDTH_LONG      72U

static const uint8_t g_blank_line[OLED_WIDTH] = {0};
static const uint8_t g_blank_short[OLED_VALUE_WIDTH_SHORT] = {0};
static const uint8_t g_blank_long[OLED_VALUE_WIDTH_LONG] = {0};

static char g_last_level[OLED_APP_TEXT_LEN + 1U];
static char g_last_theory[OLED_APP_TEXT_LEN + 1U];
static char g_last_real[OLED_APP_TEXT_LEN + 1U];
static char g_last_code[OLED_APP_TEXT_LEN + 1U];

void OLED_WriteCmd(uint8_t command)
{
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDRESS_8BIT, OLED_CMD_CONTROL,
                      I2C_MEMADD_SIZE_8BIT, &command, 1U, 100U);
}

void OLED_WriteDat(uint8_t data)
{
    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDRESS_8BIT, OLED_DATA_CONTROL,
                      I2C_MEMADD_SIZE_8BIT, &data, 1U, 100U);
}

void OLED_WriteData(const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0U))
    {
        return;
    }

    HAL_I2C_Mem_Write(&hi2c1, OLED_I2C_ADDRESS_8BIT, OLED_DATA_CONTROL,
                      I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, len, 100U);
}

void OLED_Init(void)
{
    HAL_Delay(500U);

    OLED_WriteCmd(0xAEU);
    OLED_WriteCmd(0x20U);
    OLED_WriteCmd(0x10U);
    OLED_WriteCmd(0xB0U);
    OLED_WriteCmd(0xC8U);
    OLED_WriteCmd(0x00U);
    OLED_WriteCmd(0x10U);
    OLED_WriteCmd(0x40U);
    OLED_WriteCmd(0x81U);
    OLED_WriteCmd(0xFFU);
    OLED_WriteCmd(0xA1U);
    OLED_WriteCmd(0xA6U);
    OLED_WriteCmd(0xA8U);
    OLED_WriteCmd(0x3FU);
    OLED_WriteCmd(0xA4U);
    OLED_WriteCmd(0xD3U);
    OLED_WriteCmd(0x00U);
    OLED_WriteCmd(0xD5U);
    OLED_WriteCmd(0xF0U);
    OLED_WriteCmd(0xD9U);
    OLED_WriteCmd(0x22U);
    OLED_WriteCmd(0xDAU);
    OLED_WriteCmd(0x12U);
    OLED_WriteCmd(0xDBU);
    OLED_WriteCmd(0x20U);
    OLED_WriteCmd(0x8DU);
    OLED_WriteCmd(0x14U);
    OLED_WriteCmd(0xAFU);
}

void OLED_SetPos(uint8_t x, uint8_t page)
{
    OLED_WriteCmd((uint8_t)(0xB0U + page));
    OLED_WriteCmd((uint8_t)(((x & 0xF0U) >> 4U) | 0x10U));
    OLED_WriteCmd((uint8_t)((x & 0x0FU) | 0x01U));
}

void OLED_Fill(uint8_t fill_data)
{
    uint8_t page;
    uint8_t col;
    uint8_t line[OLED_WIDTH];

    for (col = 0U; col < OLED_WIDTH; ++col)
    {
        line[col] = fill_data;
    }

    for (page = 0U; page < OLED_PAGE_COUNT; ++page)
    {
        OLED_SetPos(0U, page);
        OLED_WriteData(line, OLED_WIDTH);
    }
}

void OLED_CLS(void)
{
    OLED_Fill(0x00U);
}

void OLED_ON(void)
{
    OLED_WriteCmd(0x8DU);
    OLED_WriteCmd(0x14U);
    OLED_WriteCmd(0xAFU);
}

void OLED_OFF(void)
{
    OLED_WriteCmd(0x8DU);
    OLED_WriteCmd(0x10U);
    OLED_WriteCmd(0xAEU);
}

static const uint8_t *OLED_FindFont8x16(char ch)
{
    uint8_t index;

    if (ch == ' ')
    {
        return OLED_FONT_8X16_BLANK;
    }

    for (index = 0U; index < (uint8_t)(sizeof(OLED_FONT_8X16_TABLE) / sizeof(OLED_FONT_8X16_TABLE[0])); ++index)
    {
        if (OLED_FONT_8X16_TABLE[index].ch == ch)
        {
            return OLED_FONT_8X16_TABLE[index].data;
        }
    }

    return OLED_FONT_8X16_BLANK;
}

static void OLED_ShowText16At(uint8_t x, uint8_t row, const char *text)
{
    uint8_t page;
    const uint8_t *glyph;

    page = (uint8_t)(row * OLED_APP_ROW_PAGES);
    while (*text != '\0')
    {
        if (x > 120U)
        {
            break;
        }

        glyph = OLED_FindFont8x16(*text);
        OLED_SetPos(x, page);
        OLED_WriteData(glyph, 8U);
        OLED_SetPos(x, (uint8_t)(page + 1U));
        OLED_WriteData(&glyph[8], 8U);

        x = (uint8_t)(x + 8U);
        ++text;
    }
}

static void OLED_ClearFullRow(uint8_t row)
{
    uint8_t page;

    page = (uint8_t)(row * OLED_APP_ROW_PAGES);
    OLED_SetPos(0U, page);
    OLED_WriteData(g_blank_line, sizeof(g_blank_line));
    OLED_SetPos(0U, (uint8_t)(page + 1U));
    OLED_WriteData(g_blank_line, sizeof(g_blank_line));
}

static void OLED_ClearArea(uint8_t x, uint8_t row, uint8_t width)
{
    uint8_t page;
    const uint8_t *blank;

    page = (uint8_t)(row * OLED_APP_ROW_PAGES);
    blank = (width <= OLED_VALUE_WIDTH_SHORT) ? g_blank_short : g_blank_long;

    OLED_SetPos(x, page);
    OLED_WriteData(blank, width);
    OLED_SetPos(x, (uint8_t)(page + 1U));
    OLED_WriteData(blank, width);
}

static void OLED_ShowCN12(uint8_t x, uint8_t row, uint8_t index)
{
    uint8_t page0[OLED_FONT_CN12_SIZE];
    uint8_t page1[OLED_FONT_CN12_SIZE];
    uint8_t src_row;
    uint8_t src_col;
    uint8_t page;

    (void)memset(page0, 0, sizeof(page0));
    (void)memset(page1, 0, sizeof(page1));

    for (src_row = 0U; src_row < OLED_FONT_CN12_SIZE; ++src_row)
    {
        uint16_t row_bits;

        row_bits = (uint16_t)(((uint16_t)OLED_FONT_CN12[index][src_row * 2U] << 8U) |
                              (uint16_t)OLED_FONT_CN12[index][src_row * 2U + 1U]);

        for (src_col = 0U; src_col < OLED_FONT_CN12_SIZE; ++src_col)
        {
            uint16_t mask;

            mask = (uint16_t)(1U << (15U - src_col));
            if ((row_bits & mask) == 0U)
            {
                continue;
            }

            if (src_row < 8U)
            {
                page0[src_col] |= (uint8_t)(1U << src_row);
            }
            else
            {
                page1[src_col] |= (uint8_t)(1U << (src_row - 8U));
            }
        }
    }

    page = (uint8_t)(row * OLED_APP_ROW_PAGES);
    OLED_SetPos(x, page);
    OLED_WriteData(page0, OLED_FONT_CN12_SIZE);
    OLED_SetPos(x, (uint8_t)(page + 1U));
    OLED_WriteData(page1, OLED_FONT_CN12_SIZE);
}

void OLED_App_Init(void)
{
    (void)memset(g_last_level, 0, sizeof(g_last_level));
    (void)memset(g_last_theory, 0, sizeof(g_last_theory));
    (void)memset(g_last_real, 0, sizeof(g_last_real));
    (void)memset(g_last_code, 0, sizeof(g_last_code));

    OLED_Init();
    OLED_CLS();

    OLED_ClearFullRow(0U);
    OLED_ShowCN12(0U, 0U, OLED_CN_DANG);
    OLED_ShowCN12(14U, 0U, OLED_CN_WEI);

    OLED_ClearFullRow(1U);
    OLED_ShowCN12(0U, 1U, OLED_CN_LI);
    OLED_ShowCN12(14U, 1U, OLED_CN_LUN);
    OLED_ShowCN12(28U, 1U, OLED_CN_DIAN);
    OLED_ShowCN12(42U, 1U, OLED_CN_YA);

    OLED_ClearFullRow(2U);
    OLED_ShowCN12(0U, 2U, OLED_CN_SHI);
    OLED_ShowCN12(14U, 2U, OLED_CN_JI);
    OLED_ShowCN12(28U, 2U, OLED_CN_DIAN);
    OLED_ShowCN12(42U, 2U, OLED_CN_YA);

    OLED_ClearFullRow(3U);
}

void OLED_App_NextFontMode(void)
{
}

uint8_t OLED_App_GetFontMode(void)
{
    return 0U;
}

void OLED_App_Show(uint16_t code, uint16_t level, float theory_v, float real_v, float err_v)
{
    char line[OLED_APP_TEXT_LEN + 1U];

    (void)err_v;

    (void)snprintf(line, sizeof(line), "LV:%u", level);
    if (strcmp(g_last_level, line) != 0)
    {
        (void)strcpy(g_last_level, line);
        OLED_ClearArea(34U, 0U, OLED_VALUE_WIDTH_SHORT);
        OLED_ShowText16At(34U, 0U, g_last_level);
    }

    (void)snprintf(line, sizeof(line), "%.2fV", theory_v);
    if (strcmp(g_last_theory, line) != 0)
    {
        (void)strcpy(g_last_theory, line);
        OLED_ClearArea(58U, 1U, OLED_VALUE_WIDTH_SHORT);
        OLED_ShowText16At(58U, 1U, g_last_theory);
    }

    (void)snprintf(line, sizeof(line), "%.2fV", real_v);
    if (strcmp(g_last_real, line) != 0)
    {
        (void)strcpy(g_last_real, line);
        OLED_ClearArea(58U, 2U, OLED_VALUE_WIDTH_SHORT);
        OLED_ShowText16At(58U, 2U, g_last_real);
    }

    (void)snprintf(line, sizeof(line), "CODE:%04u", code);
    if (strcmp(g_last_code, line) != 0)
    {
        (void)strcpy(g_last_code, line);
        OLED_ClearArea(0U, 3U, OLED_VALUE_WIDTH_LONG);
        OLED_ShowText16At(0U, 3U, g_last_code);
    }
}
