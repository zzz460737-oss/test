#include "test_sensor.h"

#include <stdio.h>

#include "hcsr04.h"
#include "i2c.h"
#include "mpu6050.h"
#include "oled.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"

#define SENSOR_TEST_REFRESH_MS 200U

static uint32_t s_last_refresh_tick;
static uint8_t s_i2c_device_count;
static uint8_t s_oled_ok;
static uint8_t s_mpu_ok;
static float s_distance_cm;
static MPU6050_Data_t s_mpu_data;

static void SensorTest_WriteLine(uint8_t row, const char *text)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16s", text);
    SSD1306_SetCursor(0U, row);
    SSD1306_WriteString(line);
}

static void SensorTest_ScanI2C(void)
{
    uint8_t addr;

    s_i2c_device_count = 0U;
    s_oled_ok = 0U;

    for (addr = 1U; addr < 0x7FU; addr++)
    {
        uint16_t dev_addr = (uint16_t)(addr << 1);

        if (HAL_I2C_IsDeviceReady(&hi2c1, dev_addr, 2U, 5U) == HAL_OK)
        {
            s_i2c_device_count++;
            if (dev_addr == OLED0561_ADD)
            {
                s_oled_ok = 1U;
            }
        }
    }
}

static void SensorTest_Draw(void)
{
    char line[17];
    int distance_tenths = (int)(s_distance_cm * 10.0f + 0.5f);
    int temp_tenths = s_mpu_data.temp_centi_c / 10;

    SensorTest_WriteLine(0U, "SR04 MPU6050");

    snprintf(line, sizeof(line), "I2C:%02u O:%u M:%u",
             s_i2c_device_count, s_oled_ok, s_mpu_data.connected);
    SensorTest_WriteLine(1U, line);

    snprintf(line, sizeof(line), "D:%03d.%1dcm W:%02X",
             distance_tenths / 10, distance_tenths % 10, s_mpu_data.who_am_i);
    SensorTest_WriteLine(2U, line);

    snprintf(line, sizeof(line), "AX:%+5dmg", s_mpu_data.accel_x_mg);
    SensorTest_WriteLine(3U, line);

    snprintf(line, sizeof(line), "AY:%+5dmg", s_mpu_data.accel_y_mg);
    SensorTest_WriteLine(4U, line);

    snprintf(line, sizeof(line), "AZ:%+5dmg", s_mpu_data.accel_z_mg);
    SensorTest_WriteLine(5U, line);

    snprintf(line, sizeof(line), "G:%+4d %+4d",
             s_mpu_data.gyro_x_dps, s_mpu_data.gyro_y_dps);
    SensorTest_WriteLine(6U, line);

    snprintf(line, sizeof(line), "GZ:%+4d T:%02d.%1d",
             s_mpu_data.gyro_z_dps, temp_tenths / 10, temp_tenths % 10);
    SensorTest_WriteLine(7U, line);
}

void SensorTest_Init(void)
{
    s_last_refresh_tick = 0U;
    s_distance_cm = 0.0f;
    s_mpu_ok = 0U;
    s_mpu_data.connected = 0U;
    s_mpu_data.who_am_i = 0U;

    HCSR04_Init();
    SensorTest_ScanI2C();
    s_mpu_ok = MPU6050_Init();
    (void)s_mpu_ok;

    SSD1306_Init();
    SSD1306_Clear();
    SensorTest_Draw();
}

void SensorTest_Update(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_last_refresh_tick) < SENSOR_TEST_REFRESH_MS)
    {
        return;
    }

    s_last_refresh_tick = now;
    s_distance_cm = HCSR04_ReadDistance();
    if (MPU6050_ReadData(&s_mpu_data) == 0U)
    {
        s_mpu_data.connected = 0U;
    }
    SensorTest_Draw();
}
