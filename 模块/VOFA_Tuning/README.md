# VOFA Tuning 上位机调参模块

## 文件

- `vofa_tuning.c/h`

## 硬件接口

- USART2
- 115200 baud
- TX 使用 DMA

## 命令格式

```text
#P1=35!
#P4=0.028!
```

## 参数含义

- `P1`：yaw 外环 Kp
- `P2`：yaw 外环 Ki
- `P3`：yaw 外环 Kd
- `P4`：速度内环 Kp
- `P5`：速度内环 Ki
- `P6`：速度内环 Kd

## 遥测数据

遥测包含：

- 用户目标速度 `req/reqcm`
- 避障限速后的实际目标 `t/tcm`
- 前方距离 `d`
- 平均速度 `v/vcm`
- 左右目标速度 `rt/lt`
- 左右实际速度 `rv/lv`
- 左右 PWM `rp/lp`
- yaw、yaw 误差、yaw 修正量
- roll/pitch/yaw
