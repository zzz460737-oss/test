#include "test_encoder.h"

#include <stdio.h>

#include "encoder.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"

#define ENCODER_TEST_REFRESH_MS 100U

static uint32_t s_last_refresh_tick;
static int16_t s_last_delta1;
static int16_t s_last_delta2;

static void EncoderTest_WriteLine(uint8_t row, const char *text)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16s", text);
    SSD1306_SetCursor(0U, row);
    SSD1306_WriteString(line);
}

static void EncoderTest_Draw(void)
{
    char line[17];

    EncoderTest_WriteLine(0U, "ENCODER TEST");

    snprintf(line, sizeof(line), "R A%u B%u D%+5d",
             Encoder_GetA(ENCODER_ID_1), Encoder_GetB(ENCODER_ID_1),
             s_last_delta1);
    EncoderTest_WriteLine(1U, line);

    snprintf(line, sizeof(line), "RC:%+11ld", Encoder_GetCount(ENCODER_ID_1));
    EncoderTest_WriteLine(2U, line);

    snprintf(line, sizeof(line), "RDIR:%+2d", Encoder_GetDirection(ENCODER_ID_1));
    EncoderTest_WriteLine(3U, line);

    snprintf(line, sizeof(line), "L A%u B%u D%+5d",
             Encoder_GetA(ENCODER_ID_2), Encoder_GetB(ENCODER_ID_2),
             s_last_delta2);
    EncoderTest_WriteLine(4U, line);

    snprintf(line, sizeof(line), "LC:%+11ld", Encoder_GetCount(ENCODER_ID_2));
    EncoderTest_WriteLine(5U, line);

    snprintf(line, sizeof(line), "LDIR:%+2d", Encoder_GetDirection(ENCODER_ID_2));
    EncoderTest_WriteLine(6U, line);

    snprintf(line, sizeof(line), "T:%06lu", HAL_GetTick() / 1000UL);
    EncoderTest_WriteLine(7U, line);
}

void EncoderTest_Init(void)
{
    s_last_refresh_tick = 0U;
    s_last_delta1 = 0;
    s_last_delta2 = 0;

    Encoder_Init();
    SSD1306_Init();
    SSD1306_Clear();
    EncoderTest_Draw();
}

void EncoderTest_Update(void)
{
    uint32_t now = HAL_GetTick();

    Encoder_Update();
    if ((now - s_last_refresh_tick) < ENCODER_TEST_REFRESH_MS)
    {
        return;
    }

    s_last_refresh_tick = now;
    s_last_delta1 = Encoder_GetDelta(ENCODER_ID_1);
    s_last_delta2 = Encoder_GetDelta(ENCODER_ID_2);
    EncoderTest_Draw();
}
