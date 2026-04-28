# DS18B20 温度模块

## 文件

- `ds18b20.c/h`

## 对外接口

```c
void DS18B20_Init(void);
uint8_t DS18B20_StartConversion(void);
uint8_t DS18B20_ReadTemperature(float *temperature);
```

## 应用逻辑

应用层启动时先调用一次 `DS18B20_StartConversion()`。

之后循环中：

1. 每 `1000ms` 调用 `DS18B20_ReadTemperature()` 读取上一次转换结果。
2. 读取成功后更新 OLED 温度显示。
3. 再调用 `DS18B20_StartConversion()` 开始下一次转换。

这样避免每次读取都阻塞等待温度转换完成。
