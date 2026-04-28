# Algorithm 算法模块

## 文件

- `algorithm.c/h`

## 包含算法

- 一维 Kalman 滤波。
- 姿态角 Kalman 滤波。
- 位置式 PID。
- 增量式 PID。
- 串级 PID 辅助函数。

## KalmanAngle

用于 roll/pitch 姿态融合：

```c
void KalmanAngle_Init(...);
float KalmanAngle_Update(KalmanAngle_t *kf,
                         float acc_angle,
                         float gyro_rate,
                         float dt);
```

输入：

- `acc_angle`：加速度计算出的角度。
- `gyro_rate`：陀螺仪角速度。
- `dt`：采样周期，单位秒。

输出：

- 融合后的角度。

## PID

速度环和 yaw 外环当前使用位置式 PID：

```c
float PID_Position_Update(PID_t *pid,
                          float target,
                          float feedback,
                          float dt);
```

支持：

- 输出限幅。
- 积分限幅。
- 死区。
- 积分分离。

## 当前参数使用

- yaw 外环：`P1/P2/P3`
- 速度内环：`P4/P5/P6`

参数可通过 VOFA 上位机在线修改。
