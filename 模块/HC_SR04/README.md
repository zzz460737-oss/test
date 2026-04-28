# HC-SR04 超声波测距模块

## 文件

- `hcsr04.c/h`：当前应用使用的测距接口。
- `bsp_ultrasonic.c/h`：旧/备用超声波接口副本。

## 对外接口

```c
void HCSR04_Init(void);
float HCSR04_ReadDistance(void);
```

返回值单位为 `cm`。返回值小于等于 0 时，上层通常保留上一次有效距离。

## 应用逻辑

在 `App_Flow/test_chassis_control.c` 中：

- 测距周期：`CHASSIS_TEST_DISTANCE_MS = 150ms`
- 停车距离可设置，默认 `15cm`，范围 `8~60cm`
- 大于 `停车距离 + 30cm`：正常速度。
- `停车距离 ~ 停车距离 + 30cm`：按比例减速。
- 小于等于停车距离：锁存停车，OLED 显示“已停止”，蜂鸣器提示。

## 注意

当前测距仍是阻塞式读取，但已经放在底盘控制更新之后，减少对控制周期影响。
