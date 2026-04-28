#include "ds18b20.h"

#include "delay.h"
#include "main.h"

static void DS18B20_PinAsOutput(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = DS18B20_DQ_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DS18B20_DQ_GPIO_Port, &GPIO_InitStruct);
}

static void DS18B20_PinAsInput(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    GPIO_InitStruct.Pin = DS18B20_DQ_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DS18B20_DQ_GPIO_Port, &GPIO_InitStruct);
}

static void DS18B20_WriteBit(uint8_t bit_value)
{
    DS18B20_PinAsOutput();
    HAL_GPIO_WritePin(DS18B20_DQ_GPIO_Port, DS18B20_DQ_Pin, GPIO_PIN_RESET);
    if (bit_value != 0U)
    {
        delay_us(2);
        DS18B20_PinAsInput();
        delay_us(58);
    }
    else
    {
        delay_us(60);
        DS18B20_PinAsInput();
        delay_us(2);
    }
}

static uint8_t DS18B20_ReadBit(void)
{
    uint8_t bit_value;

    DS18B20_PinAsOutput();
    HAL_GPIO_WritePin(DS18B20_DQ_GPIO_Port, DS18B20_DQ_Pin, GPIO_PIN_RESET);
    delay_us(2);
    DS18B20_PinAsInput();
    delay_us(8);
    bit_value = (uint8_t)HAL_GPIO_ReadPin(DS18B20_DQ_GPIO_Port, DS18B20_DQ_Pin);
    delay_us(50);

    return bit_value;
}

static void DS18B20_WriteByte(uint8_t value)
{
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        DS18B20_WriteBit(value & 0x01U);
        value >>= 1;
    }
}

static uint8_t DS18B20_ReadByte(void)
{
    uint8_t i;
    uint8_t value = 0U;

    for (i = 0U; i < 8U; i++)
    {
        value >>= 1;
        if (DS18B20_ReadBit() != 0U)
        {
            value |= 0x80U;
        }
    }

    return value;
}

static uint8_t DS18B20_Reset(void)
{
    uint8_t presence;

    DS18B20_PinAsOutput();
    HAL_GPIO_WritePin(DS18B20_DQ_GPIO_Port, DS18B20_DQ_Pin, GPIO_PIN_RESET);
    delay_us(480);
    DS18B20_PinAsInput();
    delay_us(70);
    presence = (uint8_t)(HAL_GPIO_ReadPin(DS18B20_DQ_GPIO_Port, DS18B20_DQ_Pin) == GPIO_PIN_RESET);
    delay_us(410);

    return presence;
}

void DS18B20_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    DS18B20_PinAsInput();

    if (DS18B20_Reset() != 0U)
    {
        DS18B20_WriteByte(0xCCU);
        DS18B20_WriteByte(0x4EU);
        DS18B20_WriteByte(0x00U);
        DS18B20_WriteByte(0x00U);
        DS18B20_WriteByte(0x1FU);
    }
}

uint8_t DS18B20_StartConversion(void)
{
    if (DS18B20_Reset() == 0U)
    {
        return 0U;
    }

    DS18B20_WriteByte(0xCCU);
    DS18B20_WriteByte(0x44U);
    return 1U;
}

uint8_t DS18B20_ReadTemperature(float *temperature_c)
{
    uint8_t lsb;
    uint8_t msb;
    int16_t raw_temperature;

    if (temperature_c == 0)
    {
        return 0U;
    }

    if (DS18B20_Reset() == 0U)
    {
        return 0U;
    }

    DS18B20_WriteByte(0xCCU);
    DS18B20_WriteByte(0xBEU);
    lsb = DS18B20_ReadByte();
    msb = DS18B20_ReadByte();
    raw_temperature = (int16_t)(((uint16_t)msb << 8) | lsb);
    *temperature_c = (float)raw_temperature / 16.0f;

    return 1U;
}
