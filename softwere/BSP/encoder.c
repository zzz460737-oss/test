#include "encoder.h"

#include "app_config.h"
#include "tim.h"

typedef struct
{
    TIM_HandleTypeDef *htim;
    int32_t count;
    int16_t delta;
    int8_t direction;
    int8_t polarity;
    uint16_t last_counter;
} EncoderState_t;

static EncoderState_t s_encoders[] =
{
    {&htim2, 0L, 0, 0, ENCODER1_DIRECTION, 0U}, /* right: PA0/PA1, TIM2 */
    {&htim3, 0L, 0, 0, ENCODER2_DIRECTION, 0U}  /* left: PA6/PA7, TIM3 */
};

static uint16_t Encoder_ReadCounter(EncoderState_t *encoder)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(encoder->htim);
}

static EncoderState_t *Encoder_GetState(EncoderId_t id)
{
    return &s_encoders[(uint8_t)id];
}

void Encoder_Init(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)(sizeof(s_encoders) / sizeof(s_encoders[0])); i++)
    {
        (void)HAL_TIM_Encoder_Start(s_encoders[i].htim, TIM_CHANNEL_ALL);
        __HAL_TIM_SET_COUNTER(s_encoders[i].htim, 0U);
        s_encoders[i].last_counter = 0U;
        s_encoders[i].count = 0L;
        s_encoders[i].delta = 0;
        s_encoders[i].direction = 0;
    }
}

void Encoder_Update(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)(sizeof(s_encoders) / sizeof(s_encoders[0])); i++)
    {
        EncoderState_t *encoder = &s_encoders[i];
        uint16_t counter = Encoder_ReadCounter(encoder);
        int16_t raw_delta = (int16_t)(counter - encoder->last_counter);
        int16_t delta = (int16_t)(raw_delta * encoder->polarity);

        encoder->last_counter = counter;
        encoder->delta = (int16_t)(encoder->delta + delta);
        encoder->count += delta;
        if (delta > 0)
        {
            encoder->direction = 1;
        }
        else if (delta < 0)
        {
            encoder->direction = -1;
        }
        else
        {
            encoder->direction = 0;
        }
    }
}

int32_t Encoder_GetCount(EncoderId_t id)
{
    return Encoder_GetState(id)->count;
}

int16_t Encoder_GetDelta(EncoderId_t id)
{
    EncoderState_t *encoder = Encoder_GetState(id);
    int16_t delta = encoder->delta;

    encoder->delta = 0;
    return delta;
}

int8_t Encoder_GetDirection(EncoderId_t id)
{
    return Encoder_GetState(id)->direction;
}

uint8_t Encoder_GetA(EncoderId_t id)
{
    EncoderState_t *encoder = Encoder_GetState(id);

    if (encoder->htim->Instance == TIM2)
    {
        return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ? 1U : 0U;
    }

    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
}

uint8_t Encoder_GetB(EncoderId_t id)
{
    EncoderState_t *encoder = Encoder_GetState(id);

    if (encoder->htim->Instance == TIM2)
    {
        return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) ? 1U : 0U;
    }

    return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
}

void Encoder_Reset(EncoderId_t id)
{
    EncoderState_t *encoder = Encoder_GetState(id);

    __HAL_TIM_SET_COUNTER(encoder->htim, 0U);
    encoder->last_counter = 0U;
    encoder->count = 0L;
    encoder->delta = 0;
    encoder->direction = 0;
}
