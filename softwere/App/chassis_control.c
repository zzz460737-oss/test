#include "chassis_control.h"

#include "algorithm.h"
#include "encoder.h"
#include "motor_demo.h"
#include "stm32f1xx_hal.h"

#define CHASSIS_CONTROL_PERIOD_MS 50U
#define CHASSIS_TARGET_MIN_TICKS_S 0.0f
#define CHASSIS_TARGET_MAX_CM_S 60.0f
#define CHASSIS_PWM_MAX 80.0f
#define CHASSIS_YAW_MAX_SPEED_CORR 160.0f
#define CHASSIS_YAW_MIN_SPEED_CORR 0.0f
#define CHASSIS_YAW_MIN_CORR_ERROR_DEG 0.20f
#define CHASSIS_YAW_TARGET_LIMIT_RATIO 0.45f
#define CHASSIS_YAW_MIN_LIMIT 45.0f
#define CHASSIS_SPEED_PID_TRIM_MAX 12.0f
#define CHASSIS_SPEED_MIN_PWM 5.0f
#define CHASSIS_SPEED_FF_MAX_PWM 45.0f
#define CHASSIS_SPEED_FILTER_ALPHA 0.20f
#define CHASSIS_WHEEL_CIRCUMFERENCE_CM 15.0796f
#define CHASSIS_ENCODER_CPR 1040.0f
#define CHASSIS_SPEED_CM_PER_TICK (CHASSIS_WHEEL_CIRCUMFERENCE_CM / CHASSIS_ENCODER_CPR)
#define CHASSIS_TARGET_MAX_TICKS_S (CHASSIS_TARGET_MAX_CM_S / CHASSIS_SPEED_CM_PER_TICK)

static PID_t s_yaw_pid;
static PID_t s_right_speed_pid;
static PID_t s_left_speed_pid;
static ChassisControl_State_t s_state;
static uint32_t s_last_control_tick;

static float ChassisControl_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float ChassisControl_ClampFloat(float value, float min_value, float max_value)
{
    if (value > max_value)
    {
        return max_value;
    }
    if (value < min_value)
    {
        return min_value;
    }

    return value;
}

static float ChassisControl_Normalize180(float angle)
{
    while (angle > 180.0f)
    {
        angle -= 360.0f;
    }
    while (angle < -180.0f)
    {
        angle += 360.0f;
    }

    return angle;
}

static uint8_t ChassisControl_ToPwm(float value)
{
    value = ChassisControl_ClampFloat(value, 0.0f, CHASSIS_PWM_MAX);

    return (uint8_t)(value + 0.5f);
}

static float ChassisControl_SpeedFeedForward(float target_ticks_s)
{
    float pwm;

    if (target_ticks_s <= 0.0f)
    {
        return 0.0f;
    }

    pwm = CHASSIS_SPEED_MIN_PWM +
          ((CHASSIS_SPEED_FF_MAX_PWM - CHASSIS_SPEED_MIN_PWM) *
           (target_ticks_s / CHASSIS_TARGET_MAX_TICKS_S));

    return ChassisControl_ClampFloat(pwm, 0.0f, CHASSIS_PWM_MAX);
}

static void ChassisControl_ResetPid(void)
{
    PID_Reset(&s_yaw_pid);
    PID_Reset(&s_right_speed_pid);
    PID_Reset(&s_left_speed_pid);
}

static void ChassisControl_Stop(void)
{
    s_state.right_pwm = 0U;
    s_state.left_pwm = 0U;
    s_state.yaw_correction = 0.0f;
    s_state.right_target_ticks_s = 0.0f;
    s_state.left_target_ticks_s = 0.0f;
    s_state.target_cm_s = 0.0f;
    ChassisControl_ResetPid();
    Motor_Demo_StopAll();
}

void ChassisControl_Init(void)
{
    PID_Init(&s_yaw_pid, 35.0f, 0.0f, 0.0f,
             -CHASSIS_YAW_MAX_SPEED_CORR, CHASSIS_YAW_MAX_SPEED_CORR);
    PID_SetDeadband(&s_yaw_pid, 0.10f);

    PID_Init(&s_right_speed_pid, 0.028f, 0.006f, 0.0f,
             -CHASSIS_SPEED_PID_TRIM_MAX, CHASSIS_SPEED_PID_TRIM_MAX);
    PID_Init(&s_left_speed_pid, 0.028f, 0.006f, 0.0f,
             -CHASSIS_SPEED_PID_TRIM_MAX, CHASSIS_SPEED_PID_TRIM_MAX);
    PID_SetIntegralLimits(&s_right_speed_pid,
                          -CHASSIS_SPEED_PID_TRIM_MAX,
                          CHASSIS_SPEED_PID_TRIM_MAX);
    PID_SetIntegralLimits(&s_left_speed_pid,
                          -CHASSIS_SPEED_PID_TRIM_MAX,
                          CHASSIS_SPEED_PID_TRIM_MAX);
    PID_SetDeadband(&s_right_speed_pid, 4.0f);
    PID_SetDeadband(&s_left_speed_pid, 4.0f);
    PID_SetIntegralSeparation(&s_right_speed_pid, 250.0f);
    PID_SetIntegralSeparation(&s_left_speed_pid, 250.0f);

    s_state.enabled = 0U;
    s_state.target_ticks_s = 0.0f;
    s_state.target_cm_s = 0.0f;
    s_state.right_target_ticks_s = 0.0f;
    s_state.left_target_ticks_s = 0.0f;
    s_state.right_ticks_s = 0.0f;
    s_state.left_ticks_s = 0.0f;
    s_state.speed_ticks_s = 0.0f;
    s_state.speed_cm_s = 0.0f;
    s_state.yaw_target_deg = 0.0f;
    s_state.yaw_feedback_deg = 0.0f;
    s_state.yaw_error_deg = 0.0f;
    s_state.yaw_correction = 0.0f;
    s_state.right_delta = 0;
    s_state.left_delta = 0;
    s_state.right_pwm = 0U;
    s_state.left_pwm = 0U;

    Encoder_Init();
    Encoder_Reset(ENCODER_ID_1);
    Encoder_Reset(ENCODER_ID_2);
    Motor_Demo_Init();
    Motor_Demo_Enable(1U);
    Motor_Demo_StopAll();

    s_last_control_tick = HAL_GetTick();
}

void ChassisControl_Update(float yaw_deg)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - s_last_control_tick;
    float dt;
    float right_raw_ticks_s;
    float left_raw_ticks_s;
    float yaw_limit;
    float right_output;
    float left_output;

    Encoder_Update();

    if (elapsed < CHASSIS_CONTROL_PERIOD_MS)
    {
        return;
    }

    s_last_control_tick = now;
    dt = (float)elapsed * 0.001f;

    s_state.right_delta = Encoder_GetDelta(ENCODER_ID_1);
    s_state.left_delta = Encoder_GetDelta(ENCODER_ID_2);
    right_raw_ticks_s = ChassisControl_AbsFloat((float)s_state.right_delta) / dt;
    left_raw_ticks_s = ChassisControl_AbsFloat((float)s_state.left_delta) / dt;
    s_state.right_ticks_s += (right_raw_ticks_s - s_state.right_ticks_s) * CHASSIS_SPEED_FILTER_ALPHA;
    s_state.left_ticks_s += (left_raw_ticks_s - s_state.left_ticks_s) * CHASSIS_SPEED_FILTER_ALPHA;
    s_state.speed_ticks_s = (s_state.right_ticks_s + s_state.left_ticks_s) * 0.5f;
    s_state.speed_cm_s = s_state.speed_ticks_s * CHASSIS_SPEED_CM_PER_TICK;
    s_state.yaw_feedback_deg = yaw_deg;
    s_state.yaw_error_deg = ChassisControl_Normalize180(s_state.yaw_target_deg - yaw_deg);

    if ((s_state.enabled == 0U) || (s_state.target_ticks_s <= 0.0f))
    {
        ChassisControl_Stop();
        return;
    }

    s_state.yaw_correction = PID_Position_Update(&s_yaw_pid,
                                                 0.0f,
                                                 -s_state.yaw_error_deg,
                                                 dt);
    yaw_limit = s_state.target_ticks_s * CHASSIS_YAW_TARGET_LIMIT_RATIO;
    if ((s_state.target_ticks_s > 0.0f) && (yaw_limit < CHASSIS_YAW_MIN_LIMIT))
    {
        yaw_limit = CHASSIS_YAW_MIN_LIMIT;
    }
    if (yaw_limit > CHASSIS_YAW_MAX_SPEED_CORR)
    {
        yaw_limit = CHASSIS_YAW_MAX_SPEED_CORR;
    }
    s_state.yaw_correction = ChassisControl_ClampFloat(s_state.yaw_correction,
                                                       -yaw_limit,
                                                       yaw_limit);
    if (ChassisControl_AbsFloat(s_state.yaw_error_deg) >= CHASSIS_YAW_MIN_CORR_ERROR_DEG)
    {
        if ((s_state.yaw_correction > 0.0f) &&
            (s_state.yaw_correction < CHASSIS_YAW_MIN_SPEED_CORR))
        {
            s_state.yaw_correction = CHASSIS_YAW_MIN_SPEED_CORR;
        }
        else if ((s_state.yaw_correction < 0.0f) &&
                 (s_state.yaw_correction > -CHASSIS_YAW_MIN_SPEED_CORR))
        {
            s_state.yaw_correction = -CHASSIS_YAW_MIN_SPEED_CORR;
        }
    }

    s_state.left_target_ticks_s = ChassisControl_ClampFloat(s_state.target_ticks_s - s_state.yaw_correction,
                                                            0.0f,
                                                            CHASSIS_TARGET_MAX_TICKS_S);
    s_state.right_target_ticks_s = ChassisControl_ClampFloat(s_state.target_ticks_s + s_state.yaw_correction,
                                                             0.0f,
                                                             CHASSIS_TARGET_MAX_TICKS_S);

    right_output = ChassisControl_SpeedFeedForward(s_state.right_target_ticks_s) +
                   PID_Position_Update(&s_right_speed_pid,
                                       s_state.right_target_ticks_s,
                                       s_state.right_ticks_s,
                                       dt);
    left_output = ChassisControl_SpeedFeedForward(s_state.left_target_ticks_s) +
                  PID_Position_Update(&s_left_speed_pid,
                                      s_state.left_target_ticks_s,
                                      s_state.left_ticks_s,
                                      dt);

    s_state.right_pwm = ChassisControl_ToPwm(right_output);
    s_state.left_pwm = ChassisControl_ToPwm(left_output);
    Motor_Demo_SetSidePWM(s_state.left_pwm, s_state.right_pwm);
}

void ChassisControl_SetEnabled(uint8_t enabled, float yaw_deg)
{
    s_state.enabled = (enabled != 0U) ? 1U : 0U;
    if (s_state.enabled != 0U)
    {
        s_state.yaw_target_deg = yaw_deg;
        s_state.yaw_feedback_deg = yaw_deg;
        s_state.yaw_error_deg = 0.0f;
        ChassisControl_ResetPid();
    }
    else
    {
        ChassisControl_Stop();
    }
}

uint8_t ChassisControl_IsEnabled(void)
{
    return s_state.enabled;
}

void ChassisControl_SetTargetTicksPerSecond(float target_ticks_s)
{
    s_state.target_ticks_s = ChassisControl_ClampFloat(target_ticks_s,
                                                       CHASSIS_TARGET_MIN_TICKS_S,
                                                       CHASSIS_TARGET_MAX_TICKS_S);
    s_state.target_cm_s = ChassisControl_TicksToCmPerSecond(s_state.target_ticks_s);
}

void ChassisControl_AddTargetTicksPerSecond(float delta_ticks_s)
{
    ChassisControl_SetTargetTicksPerSecond(s_state.target_ticks_s + delta_ticks_s);
}

float ChassisControl_GetTargetTicksPerSecond(void)
{
    return s_state.target_ticks_s;
}

float ChassisControl_TicksToCmPerSecond(float ticks_s)
{
    return ticks_s * CHASSIS_SPEED_CM_PER_TICK;
}

float ChassisControl_CmPerSecondToTicks(float cm_s)
{
    return cm_s / CHASSIS_SPEED_CM_PER_TICK;
}

uint8_t ChassisControl_SetPidParam(uint8_t index, float value)
{
    if (value < 0.0f)
    {
        return 0U;
    }

    if (index == 1U)
    {
        s_yaw_pid.kp = value;
    }
    else if (index == 2U)
    {
        s_yaw_pid.ki = value;
    }
    else if (index == 3U)
    {
        s_yaw_pid.kd = value;
    }
    else if (index == 4U)
    {
        s_right_speed_pid.kp = value;
        s_left_speed_pid.kp = value;
    }
    else if (index == 5U)
    {
        s_right_speed_pid.ki = value;
        s_left_speed_pid.ki = value;
    }
    else if (index == 6U)
    {
        s_right_speed_pid.kd = value;
        s_left_speed_pid.kd = value;
    }
    else
    {
        return 0U;
    }

    return 1U;
}

void ChassisControl_GetPidParams(float *yaw_kp,
                                 float *yaw_ki,
                                 float *yaw_kd,
                                 float *speed_kp,
                                 float *speed_ki,
                                 float *speed_kd)
{
    if (yaw_kp != 0)
    {
        *yaw_kp = s_yaw_pid.kp;
    }
    if (yaw_ki != 0)
    {
        *yaw_ki = s_yaw_pid.ki;
    }
    if (yaw_kd != 0)
    {
        *yaw_kd = s_yaw_pid.kd;
    }
    if (speed_kp != 0)
    {
        *speed_kp = s_right_speed_pid.kp;
    }
    if (speed_ki != 0)
    {
        *speed_ki = s_right_speed_pid.ki;
    }
    if (speed_kd != 0)
    {
        *speed_kd = s_right_speed_pid.kd;
    }
}

void ChassisControl_GetState(ChassisControl_State_t *state)
{
    if (state == 0)
    {
        return;
    }

    *state = s_state;
}
