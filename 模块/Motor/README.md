# Motor 电机模块

## 文件

- `Motor.c/h`：底层电机 PWM 控制。
- `motor_demo.c/h`：四轮映射和左右侧 PWM 封装。
- `test_motor_map.c/h`：电机映射测试。

## 当前物理映射

已按实物修正四轮方向。判断标准：PWM 为正时，轮子是否让小车向前。

当前上层主要使用：

```c
void Motor_Demo_Init(void);
void Motor_Demo_Enable(uint8_t enabled);
void Motor_Demo_StopAll(void);
void Motor_Demo_SetSidePWM(uint8_t left_pwm, uint8_t right_pwm);
```

## 控制策略

只有后轮有编码器，所以速度闭环只反馈左右后轮；同侧前轮跟随后轮同侧 PWM。

底盘控制输出：

```c
Motor_Demo_SetSidePWM(left_pwm, right_pwm);
```

## 注意

当前没有主动反转制动，PWM 输出范围为正向 `0~80`。
