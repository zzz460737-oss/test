#ifndef __MOTOR_DEMO_H
#define __MOTOR_DEMO_H

#include <stdint.h>

typedef enum
{
    MOTOR_DEMO_WHEEL_LF = 0,
    MOTOR_DEMO_WHEEL_LR,
    MOTOR_DEMO_WHEEL_RF,
    MOTOR_DEMO_WHEEL_RR,
    MOTOR_DEMO_WHEEL_ALL,
    MOTOR_DEMO_WHEEL_COUNT
} MotorDemoWheel_t;

typedef enum
{
    MOTOR_DEMO_SIDE_LEFT = 0,
    MOTOR_DEMO_SIDE_RIGHT = 1
} MotorDemoSide_t;

void Motor_Demo_Init(void);
void Motor_Demo_SetPWM(uint8_t m1, uint8_t m2, uint8_t m3, uint8_t m4);
void Motor_Demo_SetWheelPWM(MotorDemoWheel_t wheel, uint8_t percent);
void Motor_Demo_SetSidePWM(uint8_t left_percent, uint8_t right_percent);
void Motor_Demo_StopAll(void);
uint16_t Motor_Demo_GetRPM(uint8_t motor_id);
void Motor_Demo_Enable(uint8_t enable);

#endif
