# Delay 延时模块

## 文件

- `delay.c/h`

## 对外接口

```c
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);
uint32_t micros(void);
```

## 当前实现

微秒计时使用 DWT->CYCCNT。

## 为什么不用 TIM2

当前 TIM2 已用于右后轮编码器 PA0/PA1，因此微秒计时不能继续占用 TIM2。

HC-SR04、DS18B20 等需要微秒延时的模块依赖此模块。
