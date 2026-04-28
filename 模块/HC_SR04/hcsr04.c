#include "hcsr04.h"

#include "delay.h"
#include "main.h"

static uint8_t HCSR04_WaitForState(GPIO_PinState state, uint32_t timeout_us)
{
    uint32_t start = micros();

    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) != state)
    {
        if ((micros() - start) >= timeout_us)
        {
            return 0;
        }
    }

    return 1;
}

void HCSR04_Init(void)
{
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

float HCSR04_ReadDistance(void)
{
    uint32_t pulse_start;
    uint32_t pulse_width;

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    delay_us(2);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    delay_us(20);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

    if (!HCSR04_WaitForState(GPIO_PIN_SET, 6000))
    {
        return 0.0f;
    }

    pulse_start = micros();
    if (!HCSR04_WaitForState(GPIO_PIN_RESET, 6000))
    {
        return 0.0f;
    }

    pulse_width = micros() - pulse_start;
    return pulse_width / HCSR04_DISTANCE_DIVISOR;
}
