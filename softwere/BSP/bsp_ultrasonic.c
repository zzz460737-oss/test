#include "bsp_ultrasonic.h"
#include "main.h"

/**
  * @brief 超声波模块初始化
  */
void Ultrasonic_Init(void)
{
    // GPIO已在CubeMX中配置，这里无需额外初始化
    // 只需确保TRIG引脚初始化为输出模式，ECHO引脚初始化为输入模式
    
    // 初始状态：TRIG低电平
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

/**
  * @brief 获取测量距离（带滤波平均）
  * @return 距离值(cm)，0表示测量失败
  */
#define MEASURE_COUNT 20 // 增加测量次数

float Hcsr04GetLength(void)
{
    uint32_t i, timeout;
    uint32_t pulse_width;
    float sum = 0;
    uint8_t valid_count = 0;
    float distances[MEASURE_COUNT]; // 存储测量结果

    // 测量多次，取更精确的平均值
    for (i = 0; i < MEASURE_COUNT; i++)
    {
        // 发送触发脉冲
        HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
        delay_us(20);      // 精确20us高电平
        HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

        // 等待ECHO上升沿（超时保护）
        timeout = 0;
        while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET)
        {
            delay_us(1);
            timeout++;
            if (timeout > 5000) // 5ms 超时
                break;
        }

        if (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET)
        {
            // 开始测量高电平持续时间
            pulse_width = 0;

            // 等待ECHO下降沿（超时保护）
            timeout = 0;
            while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET)
            {
                delay_us(1);
                pulse_width++;
                timeout++;
                if (timeout > 30000) // 30ms 超时
                    break;
            }

            // 计算距离（单位：cm）
            float distance = (float)pulse_width / 58.0f;

            // 过滤无效值（2-400cm）
            if (distance > 2.0f && distance < 400.0f)
            {
                distances[valid_count++] = distance;
            }
        }

        delay_ms(60); // 测量间隔
    }

    // 排序后去掉最大和最小的 1 个值，防止异常值
    if (valid_count > 2)
    {
        // 排序数组（升序）
        for (i = 0; i < valid_count - 1; i++)
        {
            for (uint32_t j = i + 1; j < valid_count; j++)
            {
                if (distances[i] > distances[j])
                {
                    float temp = distances[i];
                    distances[i] = distances[j];
                    distances[j] = temp;
                }
            }
        }

        // 取中间的平均值
        sum = 0;
        for (i = 1; i < valid_count - 1; i++)  // 去掉最大和最小值
        {
            sum += distances[i];
        }

        return sum / (valid_count - 2);
    }
    else
    {
        return 0.0f; // 如果测量结果无效，则返回 0
    }
}


/**
  * @brief 单次测量距离（快速但不稳定）
  * @return 距离值(cm)，0表示测量失败
  */
float Hcsr04GetLength_Single(void)
{
    uint32_t timeout;
    uint32_t pulse_width;
    
    // 发送触发脉冲
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    delay_us(20);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    
    // 等待ECHO上升沿
    timeout = 0;
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET)
    {
        delay_us(1);
        timeout++;
        if (timeout > 5000) // 5ms超时
            return 0.0f;
    }
    
    // 测量高电平持续时间
    pulse_width = 0;
    timeout = 0;
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET)
    {
        delay_us(1);
        pulse_width++;
        timeout++;
        if (timeout > 30000) // 30ms超时
            return 0.0f;
    }
    
    // 计算距离
    float distance = (float)pulse_width / 58.0f;
    
    // 返回有效范围内的距离
    if (distance > 2.0f && distance < 400.0f)
    {
        return distance;
    }
    else
    {
        return 0.0f;
    }
}

float Sr04_user(void)
{
    float distance = Hcsr04GetLength();
    return distance;
}

