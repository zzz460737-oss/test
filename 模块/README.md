# 通用模块包总览

本目录把当前工程中已经验证过的外设、算法和应用逻辑整理成“可移植模块包”。这里的文件是源码副本和接口文档，不直接参与 Keil 工程编译；真实工程仍使用原路径下的文件。

整理目标：

- 每个模块尽量只暴露必要接口。
- 文档优先描述通用输入/输出，不绑定某一个小车场景。
- 当前 STM32F103C8T6 工程的引脚、定时器、I2C、USART 等放在“当前工程适配”中说明。
- 后续移植到其它工程时，先看 `移植指南.md` 和 `通用接口清单.md`。

## 目录结构

```text
模块/
  README.md              总览
  通用接口清单.md        所有模块的输入/输出接口
  移植指南.md            移植到新工程时的步骤
  模块模板.md            后续新增模块的 README 模板
  Algorithm/             Kalman、PID 等通用算法
  OLED/                  SSD1306 显示与局部刷新
  Key/                   按键扫描和按键事件
  MPU6050_Attitude/      IMU 读取与姿态融合
  HC_SR04/               超声波测距
  DS18B20/               温度读取
  Encoder/               编码器计数
  Motor/                 电机 PWM 和轮组映射
  Buzzer/                蜂鸣器
  Delay/                 微秒/毫秒延时
  Chassis_Control/       通用差速底盘闭环控制
  VOFA_Tuning/           串口遥测和参数调试
  App_Flow/              当前演示应用流程
```

## 模块分层

### BSP 外设层

只处理硬件读写，不做复杂业务逻辑。

- `OLED`
- `Key`
- `MPU6050_Attitude/mpu6050.*`
- `HC_SR04`
- `DS18B20`
- `Encoder`
- `Motor`
- `Buzzer`
- `Delay`

### Algorithm 算法层

不直接依赖具体硬件。

- `Algorithm`
- `MPU6050_Attitude/attitude_estimator.*`
- `Chassis_Control`

### App 应用层

组合各模块形成完整功能。

- `App_Flow`
- `VOFA_Tuning`

## 当前工程适配摘要

- MCU：STM32F103C8T6
- OLED：SSD1306，I2C1
- MPU6050：I2C1
- USART2：VOFA 遥测/调参
- 右编码器：TIM2 PA0/PA1
- 左编码器：TIM3 PA6/PA7
- 微秒延时：DWT，不占用 TIM2
- 当前主入口：`ChassisControlTest_Init()` / `ChassisControlTest_Update()`

## 使用建议

移植时不要直接把整个 `模块` 目录加入 Keil。建议按功能选择：

1. 先复制 `Algorithm` 和 `Delay`。
2. 再复制需要的 BSP 外设模块。
3. 最后复制应用层或自己写应用层。
4. 根据新工程外设句柄、GPIO、定时器修改模块内部适配点。
5. 编译通过后再逐个做模块测试。
