#include "Key.h"

#include "main.h"

#define KEY_DEBOUNCE_MS 20U

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
    GPIO_PinState raw_state;
    GPIO_PinState stable_state;
    uint32_t last_change_tick;
} KeyState_t;

static KeyState_t s_keys[] =
{
    {KEY_UP_GPIO_Port, KEY_UP_Pin, GPIO_PIN_SET, GPIO_PIN_SET, 0U},
    {KEY_DOWN_GPIO_Port, KEY_DOWN_Pin, GPIO_PIN_SET, GPIO_PIN_SET, 0U},
    {KEY_SET_GPIO_Port, KEY_SET_Pin, GPIO_PIN_SET, GPIO_PIN_SET, 0U}
};

static KeyId_t s_last_pressed = KEY_ID_NONE;

static KeyState_t *Key_GetState(KeyId_t key)
{
    if ((key == KEY_ID_NONE) || (key > KEY_ID_SET))
    {
        return 0;
    }

    return &s_keys[(uint8_t)key - 1U];
}

void Key_Init(void)
{
    uint8_t i;

    s_last_pressed = KEY_ID_NONE;
    for (i = 0U; i < (uint8_t)(sizeof(s_keys) / sizeof(s_keys[0])); i++)
    {
        s_keys[i].raw_state = HAL_GPIO_ReadPin(s_keys[i].port, s_keys[i].pin);
        s_keys[i].stable_state = s_keys[i].raw_state;
        s_keys[i].last_change_tick = HAL_GetTick();
    }
}

void Key_Update(void)
{
    uint8_t i;
    uint32_t now = HAL_GetTick();

    for (i = 0U; i < (uint8_t)(sizeof(s_keys) / sizeof(s_keys[0])); i++)
    {
        GPIO_PinState raw = HAL_GPIO_ReadPin(s_keys[i].port, s_keys[i].pin);

        if (raw != s_keys[i].raw_state)
        {
            s_keys[i].raw_state = raw;
            s_keys[i].last_change_tick = now;
        }

        if ((raw != s_keys[i].stable_state) &&
            ((now - s_keys[i].last_change_tick) >= KEY_DEBOUNCE_MS))
        {
            s_keys[i].stable_state = raw;
            if (raw == GPIO_PIN_RESET)
            {
                s_last_pressed = (KeyId_t)(i + 1U);
            }
        }
    }
}

KeyId_t Key_GetPressed(void)
{
    KeyId_t key = s_last_pressed;

    s_last_pressed = KEY_ID_NONE;
    return key;
}

uint8_t Key_IsDown(KeyId_t key)
{
    KeyState_t *state = Key_GetState(key);

    if (state == 0)
    {
        return 0U;
    }

    return (state->stable_state == GPIO_PIN_RESET) ? 1U : 0U;
}

int key_getnum(void)
{
    Key_Update();
    return (int)Key_GetPressed();
}

void Key_Contral(int keynum)
{
    (void)keynum;
}
