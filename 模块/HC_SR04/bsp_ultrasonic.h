#ifndef __BSP_ULTRASONIC_H
#define __BSP_ULTRASONIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

// 超声波引脚定义 - 请根据CubeMX配置修改
//#define TRIG_GPIO_Port    GPIOA
//#define TRIG_Pin          GPIO_PIN_12
//#define ECHO_GPIO_Port    GPIOA  
//#define ECHO_Pin          GPIO_PIN_11

// 函数声明
void Ultrasonic_Init(void);
float Hcsr04GetLength(void);
float Hcsr04GetLength_Single(void);
float Sr04_user(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_ULTRASONIC_H */

