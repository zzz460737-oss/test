#include "test_oled_key.h"

#include <stdio.h>

#include "Key.h"
#include "i2c.h"
#include "oled.h"
#include "ssd1306.h"
#include "stm32f1xx_hal.h"

#define OLED_KEY_TEST_REFRESH_MS 50U
#define MPU6050_ADDR 0xD0U
#define MPU6050_WHO_AM_I_REG 0x75U

static uint16_t s_up_count;
static uint16_t s_down_count;
static uint16_t s_set_count;
static KeyId_t s_last_key = KEY_ID_NONE;
static uint32_t s_last_refresh_tick;
static uint8_t s_i2c_device_count;
static uint8_t s_oled_ok;
static uint8_t s_mpu6050_ok;
static uint8_t s_mpu6050_whoami;

static const char *OledKeyTest_KeyName(KeyId_t key)
{
    switch (key)
    {
    case KEY_ID_UP:
        return "UP  ";
    case KEY_ID_DOWN:
        return "DOWN";
    case KEY_ID_SET:
        return "SET ";
    default:
        return "NONE";
    }
}

static void OledKeyTest_WriteLine(uint8_t row, const char *text)
{
    char line[17];

    snprintf(line, sizeof(line), "%-16s", text);
    SSD1306_SetCursor(0U, row);
    SSD1306_WriteString(line);
}

static void OledKeyTest_Draw(void)
{
    char line[17];
    uint8_t up_raw = (HAL_GPIO_ReadPin(KEY_UP_GPIO_Port, KEY_UP_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t down_raw = (HAL_GPIO_ReadPin(KEY_DOWN_GPIO_Port, KEY_DOWN_Pin) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t set_raw = (HAL_GPIO_ReadPin(KEY_SET_GPIO_Port, KEY_SET_Pin) == GPIO_PIN_SET) ? 1U : 0U;

    OledKeyTest_WriteLine(0U, "OLED KEY TEST");

    snprintf(line, sizeof(line), "I2C:%02u O:%u M:%u",
             s_i2c_device_count, s_oled_ok, s_mpu6050_ok);
    OledKeyTest_WriteLine(1U, line);

    snprintf(line, sizeof(line), "WHO:%02X", s_mpu6050_whoami);
    OledKeyTest_WriteLine(2U, line);

    snprintf(line, sizeof(line), "UP R:%u D:%u C:%02u",
             up_raw, Key_IsDown(KEY_ID_UP), s_up_count);
    OledKeyTest_WriteLine(3U, line);

    snprintf(line, sizeof(line), "DN R:%u D:%u C:%02u",
             down_raw, Key_IsDown(KEY_ID_DOWN), s_down_count);
    OledKeyTest_WriteLine(4U, line);

    snprintf(line, sizeof(line), "ST R:%u D:%u C:%02u",
             set_raw, Key_IsDown(KEY_ID_SET), s_set_count);
    OledKeyTest_WriteLine(5U, line);

    snprintf(line, sizeof(line), "LAST:%s", OledKeyTest_KeyName(s_last_key));
    OledKeyTest_WriteLine(6U, line);

    snprintf(line, sizeof(line), "T:%06lu", HAL_GetTick() / 1000UL);
    OledKeyTest_WriteLine(7U, line);
}

static void OledKeyTest_ScanI2C(void)
{
    uint8_t addr;

    s_i2c_device_count = 0U;
    s_oled_ok = 0U;
    s_mpu6050_ok = 0U;
    s_mpu6050_whoami = 0U;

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
            if (dev_addr == MPU6050_ADDR)
            {
                s_mpu6050_ok = 1U;
            }
        }
    }

    if (s_mpu6050_ok != 0U)
    {
        (void)HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_WHO_AM_I_REG,
                               I2C_MEMADD_SIZE_8BIT, &s_mpu6050_whoami,
                               1U, 100U);
    }
}

void OledKeyTest_Init(void)
{
    s_up_count = 0U;
    s_down_count = 0U;
    s_set_count = 0U;
    s_last_key = KEY_ID_NONE;
    s_last_refresh_tick = 0U;

    Key_Init();
    OledKeyTest_ScanI2C();
    SSD1306_Init();
    SSD1306_Clear();
    OledKeyTest_Draw();
}

void OledKeyTest_Update(void)
{
    KeyId_t key;
    uint32_t now = HAL_GetTick();

    Key_Update();
    key = Key_GetPressed();
    if (key != KEY_ID_NONE)
    {
        s_last_key = key;
        if (key == KEY_ID_UP)
        {
            s_up_count++;
        }
        else if (key == KEY_ID_DOWN)
        {
            s_down_count++;
        }
        else if (key == KEY_ID_SET)
        {
            s_set_count++;
        }
        OledKeyTest_Draw();
    }

    if ((now - s_last_refresh_tick) >= OLED_KEY_TEST_REFRESH_MS)
    {
        s_last_refresh_tick = now;
        OledKeyTest_Draw();
    }
}
