#ifndef __DS18B20_H
#define __DS18B20_H

#include <stdint.h>

void DS18B20_Init(void);
uint8_t DS18B20_StartConversion(void);
uint8_t DS18B20_ReadTemperature(float *temperature_c);

#endif
