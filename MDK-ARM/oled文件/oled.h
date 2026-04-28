#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#define OLED_I2C_ADDRESS_8BIT       0x78U
#define OLED_I2C_ADDRESS_7BIT       0x3CU
#define OLED_CMD_CONTROL            0x00U
#define OLED_DATA_CONTROL           0x40U

void OLED_WriteCmd(uint8_t command);
void OLED_WriteDat(uint8_t data);
void OLED_WriteData(const uint8_t *data, uint16_t len);

void OLED_Init(void);
void OLED_SetPos(uint8_t x, uint8_t page);
void OLED_Fill(uint8_t fill_data);
void OLED_CLS(void);
void OLED_ON(void);
void OLED_OFF(void);

void OLED_App_Init(void);
void OLED_App_NextFontMode(void);
uint8_t OLED_App_GetFontMode(void);
void OLED_App_Show(uint16_t code, uint16_t level, float theory_v, float real_v, float err_v);

#endif
