#include "test_motor_map.h"

#include <stdio.h>

#include "Key.h"
#include "encoder.h"
#include "motor_demo.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"

#define MOTOR_MAP_STEP_PERCENT 10U
#define MOTOR_MAP_MAX_PERCENT  80U
#define MOTOR_MAP_REFRESH_MS   100U

typedef struct
{
    const char *name;
    const char *channel;
    const char *in_pins;
} MotorMapInfo_t;

static const MotorMapInfo_t s_motor_info[MOTOR_DEMO_WHEEL_COUNT] =
{
    {"LF",  "CH3 PA10", "PB4/PB5 OK"},
    {"LR",  "CH4 PA11", "PB3/PA15 REV"},
    {"RF",  "CH2 PA9",  "PB14/PB15 OK"},
    {"RR",  "CH1 PA8",  "PB13/PB12 REV"},
    {"ALL", "CH1-4 FWD", "REAR ENC ONLY"}
};

static MotorDemoWheel_t s_selected_wheel;
static uint8_t s_speed_percent;
static uint32_t s_last_refresh_tick;

static void MotorMapTest_WriteLine(uint8_t row, const char *text)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16s", text);
    SSD1306_SetCursor(0U, row);
    SSD1306_WriteString(line);
}

static void MotorMapTest_Apply(void)
{
    Motor_Demo_SetWheelPWM(s_selected_wheel, s_speed_percent);
}

static void MotorMapTest_Draw(void)
{
    char line[17];
    int32_t right_count = Encoder_GetCount(ENCODER_ID_1);
    int32_t left_count = Encoder_GetCount(ENCODER_ID_2);

    MotorMapTest_WriteLine(0U, "MOTOR MAP TEST");

    snprintf(line, sizeof(line), "W:%s PWM:%02u%%",
             s_motor_info[s_selected_wheel].name, s_speed_percent);
    MotorMapTest_WriteLine(1U, line);

    snprintf(line, sizeof(line), "%s", s_motor_info[s_selected_wheel].channel);
    MotorMapTest_WriteLine(2U, line);

    snprintf(line, sizeof(line), "%s", s_motor_info[s_selected_wheel].in_pins);
    MotorMapTest_WriteLine(3U, line);

    snprintf(line, sizeof(line), "RE:%+11ld", right_count);
    MotorMapTest_WriteLine(4U, line);

    snprintf(line, sizeof(line), "LE:%+11ld", left_count);
    MotorMapTest_WriteLine(5U, line);

    MotorMapTest_WriteLine(6U, "SET SEL U/D SPD");
    MotorMapTest_WriteLine(7U, "LF LR RF RR ALL");
}

void MotorMapTest_Init(void)
{
    s_selected_wheel = MOTOR_DEMO_WHEEL_LF;
    s_speed_percent = 0U;
    s_last_refresh_tick = 0U;

    Key_Init();
    Encoder_Init();
    Encoder_Reset(ENCODER_ID_1);
    Encoder_Reset(ENCODER_ID_2);
    Motor_Demo_Init();
    Motor_Demo_Enable(1U);
    Motor_Demo_StopAll();

    SSD1306_Init();
    SSD1306_Clear();
    MotorMapTest_Draw();
}

void MotorMapTest_Update(void)
{
    uint32_t now = HAL_GetTick();
    KeyId_t key;
    uint8_t redraw = 0U;

    Key_Update();
    Encoder_Update();
    key = Key_GetPressed();

    if (key == KEY_ID_SET)
    {
        Motor_Demo_StopAll();
        s_speed_percent = 0U;
        s_selected_wheel = (MotorDemoWheel_t)((uint8_t)s_selected_wheel + 1U);
        if (s_selected_wheel >= MOTOR_DEMO_WHEEL_COUNT)
        {
            s_selected_wheel = MOTOR_DEMO_WHEEL_LF;
        }
        Encoder_Reset(ENCODER_ID_1);
        Encoder_Reset(ENCODER_ID_2);
        redraw = 1U;
    }
    else if (key == KEY_ID_UP)
    {
        if (s_speed_percent < MOTOR_MAP_MAX_PERCENT)
        {
            s_speed_percent = (uint8_t)(s_speed_percent + MOTOR_MAP_STEP_PERCENT);
            if (s_speed_percent > MOTOR_MAP_MAX_PERCENT)
            {
                s_speed_percent = MOTOR_MAP_MAX_PERCENT;
            }
        }
        MotorMapTest_Apply();
        redraw = 1U;
    }
    else if (key == KEY_ID_DOWN)
    {
        if (s_speed_percent > MOTOR_MAP_STEP_PERCENT)
        {
            s_speed_percent = (uint8_t)(s_speed_percent - MOTOR_MAP_STEP_PERCENT);
        }
        else
        {
            s_speed_percent = 0U;
        }
        MotorMapTest_Apply();
        redraw = 1U;
    }

    if ((redraw != 0U) || ((now - s_last_refresh_tick) >= MOTOR_MAP_REFRESH_MS))
    {
        s_last_refresh_tick = now;
        MotorMapTest_Draw();
    }
}
