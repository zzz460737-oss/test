# 通用差速底盘控制模块

## 功能

本模块用于两侧差速底盘闭环控制。它不关心上层是小车、履带还是其它双侧驱动平台，只要求输入目标速度、yaw 反馈和左右侧速度反馈，输出左右侧 PWM。

## 文件

- `chassis_control.c/h`
- `app_config.h`

## 依赖

- `Algorithm`：PID。
- `Encoder`：左右侧速度反馈。
- `Motor`：左右侧 PWM 输出。
- 姿态模块：提供 yaw 角。

## 当前工程适配

- 平台：四轮小车。
- 只有左右后轮有编码器。
- 前轮跟随后轮同侧 PWM。
- 目标速度单位内部使用 `ticks/s`，显示层可换算为 `cm/s`。

## 对外接口

```c
void ChassisControl_Init(void);
void ChassisControl_Update(float yaw_deg);
void ChassisControl_SetEnabled(uint8_t enabled, float yaw_deg);
void ChassisControl_SetTargetTicksPerSecond(float target_ticks_s);
float ChassisControl_TicksToCmPerSecond(float ticks_s);
float ChassisControl_CmPerSecondToTicks(float cm_s);
void ChassisControl_GetState(ChassisControl_State_t *state);
```

## 输入数据

- `target_ticks_s`：目标速度。
- `yaw_deg`：当前 yaw。
- 左右编码器 delta。

## 输出数据

- 左右侧 PWM。
- 控制状态 `ChassisControl_State_t`，用于 OLED/VOFA 显示。

## 通用控制逻辑

1. 读取左右速度反馈。
2. 计算 yaw 误差：`yaw_target - yaw_feedback`。
3. yaw 外环 PID 输出左右速度差。
4. 生成左右目标速度。
5. 根据目标速度计算 PWM 前馈。
6. 左右速度 PID 输出 PWM 微调。
7. 合成最终左右 PWM。

## 参数接口

VOFA 中参数约定：

- `P1/P2/P3`：yaw 外环 PID。
- `P4/P5/P6`：速度内环 PID。

## 移植注意

- 如果平台不是四轮，只需要重新实现 `Motor_Demo_SetSidePWM()` 或替换输出层。
- 如果左右两侧都有多个编码器，需要在进入本模块前先融合成左右侧速度。
- 轮胎周长和编码器 CPR 必须按实物修正，否则 `cm/s` 不准。
