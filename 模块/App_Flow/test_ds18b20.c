#include "test_ds18b20.h"

#include <stdio.h>

#include "ds18b20.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"

#define DS18B20_TEST_CONVERT_MS 120U
#define DS18B20_TEST_RETRY_MS   500U

static uint32_t s_last_tick;
static uint32_t s_read_count;
static uint8_t s_waiting_conversion;
static uint8_t s_sensor_ok;
static int s_temp_tenths;

static void DS18B20Test_WriteLine(uint8_t row, const char *text)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16s", text);
    SSD1306_SetCursor(0U, row);
    SSD1306_WriteString(line);
}

static void DS18B20Test_Draw(void)
{
    char line[17];
    char sign = '+';
    int temp = s_temp_tenths;

    if (temp < 0)
    {
        sign = '-';
        temp = -temp;
    }

    DS18B20Test_WriteLine(0U, "DS18B20 TEST");

    snprintf(line, sizeof(line), "DQ:PB1 OK:%u", s_sensor_ok);
    DS18B20Test_WriteLine(1U, line);

    if (s_sensor_ok != 0U)
    {
        snprintf(line, sizeof(line), "TEMP:%c%02d.%dC", sign, temp / 10, temp % 10);
    }
    else
    {
        snprintf(line, sizeof(line), "TEMP:--.-C");
    }
    DS18B20Test_WriteLine(2U, line);

    snprintf(line, sizeof(line), "CNT:%lu", s_read_count);
    DS18B20Test_WriteLine(3U, line);

    snprintf(line, sizeof(line), "WAIT:%u", s_waiting_conversion);
    DS18B20Test_WriteLine(4U, line);

    DS18B20Test_WriteLine(5U, "PULLUP NEEDED");
    DS18B20Test_WriteLine(6U, "VCC GND DQ");
    DS18B20Test_WriteLine(7U, "RUNNING");
}

static void DS18B20Test_Start(void)
{
    s_sensor_ok = DS18B20_StartConversion();
    s_waiting_conversion = s_sensor_ok;
    s_last_tick = HAL_GetTick();
}

void DS18B20Test_Init(void)
{
    s_last_tick = 0U;
    s_read_count = 0U;
    s_waiting_conversion = 0U;
    s_sensor_ok = 0U;
    s_temp_tenths = 0;

    DS18B20_Init();
    SSD1306_Init();
    SSD1306_Clear();
    DS18B20Test_Draw();
    DS18B20Test_Start();
}

void DS18B20Test_Update(void)
{
    uint32_t now = HAL_GetTick();

    if (s_waiting_conversion != 0U)
    {
        if ((now - s_last_tick) >= DS18B20_TEST_CONVERT_MS)
        {
            float temp_c = 0.0f;

            s_sensor_ok = DS18B20_ReadTemperature(&temp_c);
            if (s_sensor_ok != 0U)
            {
                if (temp_c >= 0.0f)
                {
                    s_temp_tenths = (int)(temp_c * 10.0f + 0.5f);
                }
                else
                {
                    s_temp_tenths = (int)(temp_c * 10.0f - 0.5f);
                }
                s_read_count++;
            }
            s_waiting_conversion = 0U;
            s_last_tick = now;
            DS18B20Test_Draw();
        }
        return;
    }

    if ((now - s_last_tick) >= DS18B20_TEST_RETRY_MS)
    {
        DS18B20Test_Start();
        DS18B20Test_Draw();
    }
}
