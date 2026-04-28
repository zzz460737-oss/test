#include "delay.h"
#include "stm32f1xx_hal.h"

static uint32_t delay_ticks_per_us;

void DWT_Init(void)
{
    delay_ticks_per_us = SystemCoreClock / 1000000U;
    if (delay_ticks_per_us == 0U)
    {
        delay_ticks_per_us = 1U;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * us 延时
 */
void delay_us(uint32_t us)
{
    uint32_t start = micros();

    while ((micros() - start) < us)
    {
    }
}

/**
 * ms 延时
 */
void delay_ms(uint32_t ms)
{
    while (ms--)
    {
        delay_us(1000);
    }
}

/**
 * 当前运行时间（us）
 */
uint32_t micros(void)
{
    return DWT->CYCCNT / delay_ticks_per_us;
}

/**
 * 当前运行时间（ms）
 */
uint32_t millis(void)
{
    return HAL_GetTick();
}
