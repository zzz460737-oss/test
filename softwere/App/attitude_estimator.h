#ifndef __ATTITUDE_ESTIMATOR_H
#define __ATTITUDE_ESTIMATOR_H

#include <stdint.h>

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float gyro_z_bias_dps;
    float gyro_z_dps;
    uint8_t calibrated;
    uint8_t connected;
} AttitudeEuler_t;

void AttitudeEstimator_Init(void);
void AttitudeEstimator_Update(void);
void AttitudeEstimator_GetEuler(AttitudeEuler_t *euler);
void AttitudeEstimator_ResetYaw(void);
uint8_t AttitudeEstimator_CalibrateGyroZ(uint16_t samples);

#endif
