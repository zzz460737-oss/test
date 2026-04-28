# IMU 姿态融合模块

## 功能

本模块用于从 IMU 读取加速度和陀螺仪数据，并输出欧拉角。当前源码使用 MPU6050，但上层应用只依赖 `AttitudeEstimator_*` 接口，因此后续可替换为其它 IMU。

## 文件

- `mpu6050.c/h`：IMU 设备驱动，负责寄存器初始化和原始数据读取。
- `attitude_estimator.c/h`：姿态估计层，负责零偏校准、Kalman 融合和 yaw 积分。

## 依赖

- I2C 读写。
- `Algorithm` 模块中的 `KalmanAngle`。
- 系统毫秒计时，用于计算 `dt`。

## 当前工程适配

- 设备：MPU6050
- 总线：I2C1
- 与 OLED 共用 I2C1
- yaw 在启动运行时会重置为 0，作为当前方向参考。

## 对外接口

```c
void AttitudeEstimator_Init(void);
void AttitudeEstimator_Update(void);
void AttitudeEstimator_GetEuler(AttitudeEuler_t *euler);
void AttitudeEstimator_ResetYaw(void);
```

## 输出数据

```c
typedef struct
{
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float gyro_z_bias_dps;
    float gyro_z_dps;
    uint8_t calibrated;
} AttitudeEuler_t;
```

## 通用算法逻辑

1. 初始化 IMU 并设置量程。
2. 静止采样估计陀螺仪零偏。
3. 用加速度计算 roll/pitch 测量角。
4. 用陀螺仪角速度预测角度。
5. roll/pitch 使用 Kalman 融合。
6. yaw 在没有磁力计时使用 Z 轴角速度积分。
7. 上层可调用 `AttitudeEstimator_ResetYaw()` 将当前朝向设为 yaw=0。

## 移植接口边界

如果换成其它 IMU，只需要保证姿态估计层能获得：

- `acc_x/acc_y/acc_z`
- `gyro_x/gyro_y/gyro_z`
- 采样周期 `dt`

上层仍然读取 `AttitudeEuler_t`，不需要知道底层 IMU 型号。

## 注意

- 无磁力计时 yaw 会随时间漂移。
- roll/pitch 可长期稳定，yaw 适合短时间直线修正。
- 如果安装方向变化，需要调整轴映射和符号。
