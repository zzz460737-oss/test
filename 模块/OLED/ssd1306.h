#ifndef __SSD1306_H
#define __SSD1306_H

#include <stdint.h>

#define SSD1306_CN_MU      0U
#define SSD1306_CN_BIAO    1U
#define SSD1306_CN_SU      2U
#define SSD1306_CN_SHI     3U
#define SSD1306_CN_JI      4U
#define SSD1306_CN_JU      5U
#define SSD1306_CN_LI      6U
#define SSD1306_CN_WEN     7U
#define SSD1306_CN_DU      8U
#define SSD1306_CN_YI      9U
#define SSD1306_CN_TING    10U
#define SSD1306_CN_ZHI     11U
#define SSD1306_CN_XUAN    12U
#define SSD1306_CN_ZE      13U
#define SSD1306_CN_MO      14U
#define SSD1306_CN_SHI2    15U
#define SSD1306_CN_YI2     16U
#define SSD1306_CN_JIAN    17U
#define SSD1306_CN_QI      18U
#define SSD1306_CN_DONG    19U
#define SSD1306_CN_SHE     20U
#define SSD1306_CN_ZHI2    21U
#define SSD1306_CN_CHAO    22U
#define SSD1306_CN_SHENG   23U
#define SSD1306_CN_BO      24U
#define SSD1306_CN_JU2     25U
#define SSD1306_CN_LI2     26U
#define SSD1306_CN_FAN     27U
#define SSD1306_CN_HUI     28U

void SSD1306_Init(void);
void SSD1306_Clear(void);
void SSD1306_UpdateScreen(void);
void SSD1306_SetCursor(uint8_t x, uint8_t y);
void SSD1306_WriteString(char *str);
void SSD1306_WriteNumber(int num);
void SSD1306_ClearRow16(uint8_t row);
void SSD1306_ClearArea16(uint8_t x, uint8_t row, uint8_t width);
void SSD1306_WriteText16(uint8_t x, uint8_t row, const char *str);
void SSD1306_WriteCN12(uint8_t x, uint8_t row, uint8_t index);

#endif
