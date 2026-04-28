#include "buzzer.h"

#include "app_config.h"

static uint8_t s_buzzer_active = 0U;
static uint8_t s_buzzer_timed = 0U;
static uint32_t s_buzzer_stop_tick = 0U;

static void Buzzer_Write(uint8_t active)
{
#if BUZZER_ACTIVE_LEVEL
    HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin,
                      (active != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin,
                      (active != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#endif
}

void Buzzer_Init(void)
{
    Buzzer_Off();
}

void Buzzer_On(void)
{
    Buzzer_Write(1U);
    s_buzzer_active = 1U;
    s_buzzer_timed = 0U;
}

void Buzzer_Off(void)
{
    Buzzer_Write(0U);
    s_buzzer_active = 0U;
    s_buzzer_timed = 0U;
}

void Buzzer_BeepMs(uint16_t ms)
{
    if (ms == 0U)
    {
        Buzzer_Off();
        return;
    }

    Buzzer_Write(1U);
    s_buzzer_active = 1U;
    s_buzzer_timed = 1U;
    s_buzzer_stop_tick = HAL_GetTick() + ms;
}

void Buzzer_Update(void)
{
    if ((s_buzzer_active != 0U) && (s_buzzer_timed != 0U))
    {
        if ((int32_t)(HAL_GetTick() - s_buzzer_stop_tick) >= 0)
        {
            Buzzer_Off();
        }
    }
}
