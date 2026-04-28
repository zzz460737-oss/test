#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

typedef struct
{
    int16_t accel_x_mg;
    int16_t accel_y_mg;
    int16_t accel_z_mg;
    int16_t gyro_x_dps;
    int16_t gyro_y_dps;
    int16_t gyro_z_dps;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
    int16_t temp_centi_c;
    uint8_t who_am_i;
    uint8_t connected;
} MPU6050_Data_t;

uint8_t MPU6050_Init(void);
uint8_t MPU6050_ReadData(MPU6050_Data_t *data);
uint8_t MPU6050_ReadWhoAmI(uint8_t *who_am_i);

#endif
