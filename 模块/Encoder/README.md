# Encoder 编码器模块

## 文件

- `encoder.c/h`
- `test_encoder.c/h`

## 硬件接口

- 右后轮编码器：TIM2，PA0/PA1。
- 左后轮编码器：TIM3，PA6/PA7。
- 只有左右后轮有编码器，前轮不参与速度反馈。

## 对外接口

```c
void Encoder_Init(void);
void Encoder_Update(void);
int16_t Encoder_GetDelta(EncoderId_t id);
void Encoder_Reset(EncoderId_t id);
```

## 当前逻辑

`Encoder_Update()` 读取 TIM 编码器计数变化，并累加 delta。

`Encoder_GetDelta()` 返回累加值并清零，用于 50ms 控制周期内不漏脉冲。

## 方向

当前右侧编码器方向曾经为负，已经在软件侧修正。方向配置在原工程 `app_config.h` 中。

## 注意

TIM2 已被编码器占用，微秒延时不要再使用 TIM2；当前 `Delay` 模块已改用 DWT。
