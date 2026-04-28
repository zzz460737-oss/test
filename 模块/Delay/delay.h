#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f1xx_hal.h"

// 初始化 DWT
void DWT_Init(void);

// 微秒延时
void delay_us(uint32_t us);

// 毫秒延时
void delay_ms(uint32_t ms);

// 获取时间（us）
uint32_t micros(void);

// 获取时间（ms）
uint32_t millis(void);

#endif
