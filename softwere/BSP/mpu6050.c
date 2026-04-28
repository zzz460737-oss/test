#include "mpu6050.h"

#include "i2c.h"

#define MPU6050_ADDR             0xD0U
#define MPU6050_REG_SMPLRT_DIV   0x19U
#define MPU6050_REG_CONFIG       0x1AU
#define MPU6050_REG_GYRO_CONFIG  0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1   0x6BU
#define MPU6050_REG_WHO_AM_I     0x75U

static uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t value)
{
    return (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                              &value, 1U, 100U) == HAL_OK) ? 1U : 0U;
}

static uint8_t MPU6050_ReadRegs(uint8_t reg, uint8_t *data, uint16_t len)
{
    return (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT,
                             data, len, 100U) == HAL_OK) ? 1U : 0U;
}

static int16_t MPU6050_ToInt16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)((uint16_t)msb << 8 | lsb);
}

uint8_t MPU6050_ReadWhoAmI(uint8_t *who_am_i)
{
    if (who_am_i == 0)
    {
        return 0U;
    }

    return MPU6050_ReadRegs(MPU6050_REG_WHO_AM_I, who_am_i, 1U);
}

uint8_t MPU6050_Init(void)
{
    uint8_t who = 0U;

    if (MPU6050_ReadWhoAmI(&who) == 0U)
    {
        return 0U;
    }

    if ((who != 0x68U) && (who != 0x69U))
    {
        return 0U;
    }

    if (MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x00U) == 0U)
    {
        return 0U;
    }
    HAL_Delay(10U);

    (void)MPU6050_WriteReg(MPU6050_REG_SMPLRT_DIV, 0x07U);
    (void)MPU6050_WriteReg(MPU6050_REG_CONFIG, 0x06U);
    (void)MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, 0x00U);
    (void)MPU6050_WriteReg(MPU6050_REG_ACCEL_CONFIG, 0x00U);

    return 1U;
}

uint8_t MPU6050_ReadData(MPU6050_Data_t *data)
{
    uint8_t raw[14];
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;

    if (data == 0)
    {
        return 0U;
    }

    data->connected = 0U;
    data->who_am_i = 0U;

    if (MPU6050_ReadWhoAmI(&data->who_am_i) == 0U)
    {
        return 0U;
    }

    if (MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, raw, sizeof(raw)) == 0U)
    {
        return 0U;
    }

    accel_x = MPU6050_ToInt16(raw[0], raw[1]);
    accel_y = MPU6050_ToInt16(raw[2], raw[3]);
    accel_z = MPU6050_ToInt16(raw[4], raw[5]);
    temp = MPU6050_ToInt16(raw[6], raw[7]);
    gyro_x = MPU6050_ToInt16(raw[8], raw[9]);
    gyro_y = MPU6050_ToInt16(raw[10], raw[11]);
    gyro_z = MPU6050_ToInt16(raw[12], raw[13]);

    data->accel_x_mg = (int16_t)((int32_t)accel_x * 1000L / 16384L);
    data->accel_y_mg = (int16_t)((int32_t)accel_y * 1000L / 16384L);
    data->accel_z_mg = (int16_t)((int32_t)accel_z * 1000L / 16384L);
    data->gyro_x_dps = (int16_t)(gyro_x / 131);
    data->gyro_y_dps = (int16_t)(gyro_y / 131);
    data->gyro_z_dps = (int16_t)(gyro_z / 131);
    data->gyro_x_raw = gyro_x;
    data->gyro_y_raw = gyro_y;
    data->gyro_z_raw = gyro_z;
    data->temp_centi_c = (int16_t)(((int32_t)temp * 100L) / 340L + 3653L);
    data->connected = 1U;

    return 1U;
}
