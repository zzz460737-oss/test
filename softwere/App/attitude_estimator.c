#include "attitude_estimator.h"

#include <math.h>

#include "algorithm.h"
#include "mpu6050.h"
#include "stm32f1xx_hal.h"

#define ATTITUDE_UPDATE_MS 10U
#define ATTITUDE_RAD_TO_DEG 57.2957795f
#define ATTITUDE_GYRO_SCALE 131.0f
#define ATTITUDE_GYRO_Z_DEADBAND_DPS 0.05f

static KalmanAngle_t s_roll_kf;
static KalmanAngle_t s_pitch_kf;
static AttitudeEuler_t s_euler;
static uint32_t s_last_tick;

static float AttitudeEstimator_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float AttitudeEstimator_AccRoll(const MPU6050_Data_t *data)
{
    return atan2f((float)data->accel_y_mg, (float)data->accel_z_mg) * ATTITUDE_RAD_TO_DEG;
}

static float AttitudeEstimator_AccPitch(const MPU6050_Data_t *data)
{
    float ay = (float)data->accel_y_mg;
    float az = (float)data->accel_z_mg;

    return atan2f(-(float)data->accel_x_mg, sqrtf(ay * ay + az * az)) * ATTITUDE_RAD_TO_DEG;
}

static float AttitudeEstimator_Normalize180(float angle)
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

void AttitudeEstimator_Init(void)
{
    MPU6050_Data_t data;
    float init_roll = 0.0f;
    float init_pitch = 0.0f;

    s_euler.roll_deg = 0.0f;
    s_euler.pitch_deg = 0.0f;
    s_euler.yaw_deg = 0.0f;
    s_euler.gyro_z_bias_dps = 0.0f;
    s_euler.gyro_z_dps = 0.0f;
    s_euler.calibrated = 0U;
    s_euler.connected = MPU6050_Init();

    if ((s_euler.connected != 0U) && (MPU6050_ReadData(&data) != 0U))
    {
        init_roll = AttitudeEstimator_AccRoll(&data);
        init_pitch = AttitudeEstimator_AccPitch(&data);
    }

    KalmanAngle_Init(&s_roll_kf, 0.001f, 0.003f, 0.03f, init_roll);
    KalmanAngle_Init(&s_pitch_kf, 0.001f, 0.003f, 0.03f, init_pitch);

    s_euler.roll_deg = init_roll;
    s_euler.pitch_deg = init_pitch;
    if (s_euler.connected != 0U)
    {
        (void)AttitudeEstimator_CalibrateGyroZ(200U);
    }
    s_last_tick = HAL_GetTick();
}

uint8_t AttitudeEstimator_CalibrateGyroZ(uint16_t samples)
{
    MPU6050_Data_t data;
    uint16_t i;
    int32_t sum = 0L;

    if ((samples == 0U) || (s_euler.connected == 0U))
    {
        return 0U;
    }

    for (i = 0U; i < samples; i++)
    {
        if (MPU6050_ReadData(&data) == 0U)
        {
            s_euler.calibrated = 0U;
            return 0U;
        }

        sum += data.gyro_z_raw;
        HAL_Delay(2U);
    }

    s_euler.gyro_z_bias_dps = ((float)sum / (float)samples) / ATTITUDE_GYRO_SCALE;
    s_euler.gyro_z_dps = 0.0f;
    s_euler.yaw_deg = 0.0f;
    s_euler.calibrated = 1U;
    s_last_tick = HAL_GetTick();

    return 1U;
}

void AttitudeEstimator_Update(void)
{
    MPU6050_Data_t data;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - s_last_tick;
    float dt;
    float acc_roll;
    float acc_pitch;
    float gyro_z_dps;

    if (elapsed < ATTITUDE_UPDATE_MS)
    {
        return;
    }

    s_last_tick = now;
    dt = (float)elapsed * 0.001f;

    if (MPU6050_ReadData(&data) == 0U)
    {
        s_euler.connected = 0U;
        return;
    }

    s_euler.connected = data.connected;
    acc_roll = AttitudeEstimator_AccRoll(&data);
    acc_pitch = AttitudeEstimator_AccPitch(&data);

    s_euler.roll_deg = KalmanAngle_Update(&s_roll_kf, acc_roll, (float)data.gyro_x_dps, dt);
    s_euler.pitch_deg = KalmanAngle_Update(&s_pitch_kf, acc_pitch, (float)data.gyro_y_dps, dt);
    gyro_z_dps = ((float)data.gyro_z_raw / ATTITUDE_GYRO_SCALE) - s_euler.gyro_z_bias_dps;
    if (AttitudeEstimator_AbsFloat(gyro_z_dps) < ATTITUDE_GYRO_Z_DEADBAND_DPS)
    {
        gyro_z_dps = 0.0f;
    }
    s_euler.gyro_z_dps = gyro_z_dps;
    s_euler.yaw_deg = AttitudeEstimator_Normalize180(s_euler.yaw_deg + gyro_z_dps * dt);
}

void AttitudeEstimator_GetEuler(AttitudeEuler_t *euler)
{
    if (euler == 0)
    {
        return;
    }

    *euler = s_euler;
}

void AttitudeEstimator_ResetYaw(void)
{
    s_euler.yaw_deg = 0.0f;
    s_euler.gyro_z_dps = 0.0f;
    s_last_tick = HAL_GetTick();
}
