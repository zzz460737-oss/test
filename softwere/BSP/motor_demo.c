#include "motor_demo.h"

#include "main.h"
#include "tim.h"

static uint8_t s_motor_pwm[4];

typedef struct
{
    GPIO_TypeDef *in1_port;
    uint16_t in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t in2_pin;
    uint32_t tim_channel;
    uint8_t pwm_index;
    GPIO_PinState forward_in1;
    GPIO_PinState forward_in2;
} MotorDemoChannel_t;

static const MotorDemoChannel_t s_wheels[MOTOR_DEMO_WHEEL_ALL] =
{
    {RF_IN1_GPIO_Port, RF_IN1_Pin, RF_IN2_GPIO_Port, RF_IN2_Pin, TIM_CHANNEL_3, 2U, GPIO_PIN_SET,   GPIO_PIN_RESET}, /* LF: old RF channel */
    {RR_IN1_GPIO_Port, RR_IN1_Pin, RR_IN2_GPIO_Port, RR_IN2_Pin, TIM_CHANNEL_4, 3U, GPIO_PIN_RESET, GPIO_PIN_SET},   /* LR: old RR channel, reversed */
    {LR_IN1_GPIO_Port, LR_IN1_Pin, LR_IN2_GPIO_Port, LR_IN2_Pin, TIM_CHANNEL_2, 1U, GPIO_PIN_SET,   GPIO_PIN_RESET}, /* RF: old LR channel */
    {LF_IN1_GPIO_Port, LF_IN1_Pin, LF_IN2_GPIO_Port, LF_IN2_Pin, TIM_CHANNEL_1, 0U, GPIO_PIN_RESET, GPIO_PIN_SET}   /* RR: old LF channel, reversed */
};

static uint8_t Motor_Demo_ClampPercent(uint8_t value)
{
    return (value > 100U) ? 100U : value;
}

static uint32_t Motor_Demo_PercentToCompare(uint8_t percent)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;

    return (period * percent) / 100U;
}

static void Motor_Demo_SetCompare(uint32_t channel, uint8_t percent)
{
    __HAL_TIM_SET_COMPARE(&htim1, channel, Motor_Demo_PercentToCompare(percent));
}

static void Motor_Demo_SetForward(MotorDemoWheel_t wheel)
{
    const MotorDemoChannel_t *motor = &s_wheels[(uint8_t)wheel];

    HAL_GPIO_WritePin(motor->in1_port, motor->in1_pin, motor->forward_in1);
    HAL_GPIO_WritePin(motor->in2_port, motor->in2_pin, motor->forward_in2);
}

void Motor_Demo_Init(void)
{
    uint8_t i;

    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

    for (i = 0U; i < (uint8_t)MOTOR_DEMO_WHEEL_ALL; i++)
    {
        Motor_Demo_SetForward((MotorDemoWheel_t)i);
    }

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    Motor_Demo_SetPWM(0, 0, 0, 0);
}

void Motor_Demo_Enable(uint8_t enable)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, (enable != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Demo_SetPWM(uint8_t m1, uint8_t m2, uint8_t m3, uint8_t m4)
{
    s_motor_pwm[0] = Motor_Demo_ClampPercent(m1);
    s_motor_pwm[1] = Motor_Demo_ClampPercent(m2);
    s_motor_pwm[2] = Motor_Demo_ClampPercent(m3);
    s_motor_pwm[3] = Motor_Demo_ClampPercent(m4);

    Motor_Demo_SetCompare(TIM_CHANNEL_1, s_motor_pwm[0]);
    Motor_Demo_SetCompare(TIM_CHANNEL_2, s_motor_pwm[1]);
    Motor_Demo_SetCompare(TIM_CHANNEL_3, s_motor_pwm[2]);
    Motor_Demo_SetCompare(TIM_CHANNEL_4, s_motor_pwm[3]);
}

void Motor_Demo_SetWheelPWM(MotorDemoWheel_t wheel, uint8_t percent)
{
    uint8_t value = Motor_Demo_ClampPercent(percent);
    uint8_t i;

    if (wheel == MOTOR_DEMO_WHEEL_ALL)
    {
        for (i = 0U; i < (uint8_t)MOTOR_DEMO_WHEEL_ALL; i++)
        {
            Motor_Demo_SetForward((MotorDemoWheel_t)i);
            s_motor_pwm[s_wheels[i].pwm_index] = value;
            Motor_Demo_SetCompare(s_wheels[i].tim_channel, value);
        }
        return;
    }

    Motor_Demo_SetPWM(0U, 0U, 0U, 0U);
    if (wheel < MOTOR_DEMO_WHEEL_ALL)
    {
        Motor_Demo_SetForward(wheel);
        s_motor_pwm[s_wheels[(uint8_t)wheel].pwm_index] = value;
        Motor_Demo_SetCompare(s_wheels[(uint8_t)wheel].tim_channel, value);
    }
}

void Motor_Demo_SetSidePWM(uint8_t left_percent, uint8_t right_percent)
{
    uint8_t left = Motor_Demo_ClampPercent(left_percent);
    uint8_t right = Motor_Demo_ClampPercent(right_percent);

    Motor_Demo_SetForward(MOTOR_DEMO_WHEEL_LF);
    Motor_Demo_SetForward(MOTOR_DEMO_WHEEL_LR);
    Motor_Demo_SetForward(MOTOR_DEMO_WHEEL_RF);
    Motor_Demo_SetForward(MOTOR_DEMO_WHEEL_RR);

    s_motor_pwm[s_wheels[MOTOR_DEMO_WHEEL_LF].pwm_index] = left;
    s_motor_pwm[s_wheels[MOTOR_DEMO_WHEEL_LR].pwm_index] = left;
    s_motor_pwm[s_wheels[MOTOR_DEMO_WHEEL_RF].pwm_index] = right;
    s_motor_pwm[s_wheels[MOTOR_DEMO_WHEEL_RR].pwm_index] = right;

    Motor_Demo_SetCompare(s_wheels[MOTOR_DEMO_WHEEL_LF].tim_channel, left);
    Motor_Demo_SetCompare(s_wheels[MOTOR_DEMO_WHEEL_LR].tim_channel, left);
    Motor_Demo_SetCompare(s_wheels[MOTOR_DEMO_WHEEL_RF].tim_channel, right);
    Motor_Demo_SetCompare(s_wheels[MOTOR_DEMO_WHEEL_RR].tim_channel, right);
}

void Motor_Demo_StopAll(void)
{
    Motor_Demo_SetPWM(0U, 0U, 0U, 0U);
}

uint16_t Motor_Demo_GetRPM(uint8_t motor_id)
{
    if ((motor_id < 1U) || (motor_id > 4U))
    {
        return 0U;
    }

    return (uint16_t)(s_motor_pwm[motor_id - 1U] * 4U);
}
