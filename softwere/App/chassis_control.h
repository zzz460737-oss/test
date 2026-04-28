#ifndef __CHASSIS_CONTROL_H
#define __CHASSIS_CONTROL_H

#include <stdint.h>

typedef struct
{
    uint8_t enabled;
    float target_ticks_s;
    float target_cm_s;
    float right_target_ticks_s;
    float left_target_ticks_s;
    float right_ticks_s;
    float left_ticks_s;
    float speed_ticks_s;
    float speed_cm_s;
    float yaw_target_deg;
    float yaw_feedback_deg;
    float yaw_error_deg;
    float yaw_correction;
    int16_t right_delta;
    int16_t left_delta;
    uint8_t right_pwm;
    uint8_t left_pwm;
} ChassisControl_State_t;

void ChassisControl_Init(void);
void ChassisControl_Update(float yaw_deg);
void ChassisControl_SetEnabled(uint8_t enabled, float yaw_deg);
uint8_t ChassisControl_IsEnabled(void);
void ChassisControl_SetTargetTicksPerSecond(float target_ticks_s);
void ChassisControl_AddTargetTicksPerSecond(float delta_ticks_s);
float ChassisControl_GetTargetTicksPerSecond(void);
float ChassisControl_TicksToCmPerSecond(float ticks_s);
float ChassisControl_CmPerSecondToTicks(float cm_s);
uint8_t ChassisControl_SetPidParam(uint8_t index, float value);
void ChassisControl_GetPidParams(float *yaw_kp,
                                 float *yaw_ki,
                                 float *yaw_kd,
                                 float *speed_kp,
                                 float *speed_ki,
                                 float *speed_kd);
void ChassisControl_GetState(ChassisControl_State_t *state);

#endif
