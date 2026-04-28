#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

typedef enum
{
    ENCODER_ID_1 = 0,
    ENCODER_ID_2 = 1
} EncoderId_t;

void Encoder_Init(void);
void Encoder_Update(void);
int32_t Encoder_GetCount(EncoderId_t id);
int16_t Encoder_GetDelta(EncoderId_t id);
int8_t Encoder_GetDirection(EncoderId_t id);
uint8_t Encoder_GetA(EncoderId_t id);
uint8_t Encoder_GetB(EncoderId_t id);
void Encoder_Reset(EncoderId_t id);

#endif
