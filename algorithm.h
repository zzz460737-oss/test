#ifndef __ALGORITHM_H
#define __ALGORITHM_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef float alg_float_t;

/* ============================
 * 通用工具
 * ============================ */

#ifndef ALG_EPSILON
#define ALG_EPSILON   (1.0e-6f)
#endif

/* ============================
 * 一维卡尔曼滤波
 * 适合：ADC采样、电压、电流、距离、温度等单变量滤波
 * ============================ */

typedef struct
{
    alg_float_t x;      // 当前估计值
    alg_float_t p;      // 当前估计误差协方差
    alg_float_t q;      // 过程噪声
    alg_float_t r;      // 测量噪声
    alg_float_t k;      // 卡尔曼增益
} Kalman1D_t;

void Kalman1D_Init(Kalman1D_t *kf,
                   alg_float_t q,
                   alg_float_t r,
                   alg_float_t init_x,
                   alg_float_t init_p);

void Kalman1D_Reset(Kalman1D_t *kf,
                    alg_float_t init_x,
                    alg_float_t init_p);

alg_float_t Kalman1D_Update(Kalman1D_t *kf,
                            alg_float_t measurement);


/* ============================
 * 姿态角卡尔曼滤波
 * 适合：加速度计角度 + 陀螺仪角速度融合
 * 常用于 MPU6050 / ICM 系列
 * ============================ */

typedef struct
{
    alg_float_t angle;      // 滤波后的角度
    alg_float_t bias;       // 陀螺仪零偏
    alg_float_t rate;       // 去除零偏后的角速度

    alg_float_t P00;
    alg_float_t P01;
    alg_float_t P10;
    alg_float_t P11;

    alg_float_t Q_angle;    // 角度过程噪声
    alg_float_t Q_bias;     // 零偏过程噪声
    alg_float_t R_measure;  // 测量噪声
} KalmanAngle_t;

void KalmanAngle_Init(KalmanAngle_t *kf,
                      alg_float_t q_angle,
                      alg_float_t q_bias,
                      alg_float_t r_measure,
                      alg_float_t init_angle);

void KalmanAngle_Reset(KalmanAngle_t *kf,
                       alg_float_t init_angle);

alg_float_t KalmanAngle_Update(KalmanAngle_t *kf,
                               alg_float_t acc_angle,
                               alg_float_t gyro_rate,
                               alg_float_t dt);


/* ============================
 * PID 控制器
 * ============================ */

typedef struct
{
    alg_float_t kp;
    alg_float_t ki;
    alg_float_t kd;

    alg_float_t target;
    alg_float_t feedback;

    alg_float_t error;
    alg_float_t last_error;
    alg_float_t prev_error;

    alg_float_t integral;
    alg_float_t derivative;

    alg_float_t output;
    alg_float_t last_output;

    alg_float_t out_min;
    alg_float_t out_max;

    alg_float_t integral_min;
    alg_float_t integral_max;

    alg_float_t deadband;

    /*
     * 积分分离阈值：
     * 0 或负数表示关闭积分分离；
     * 当 |error| > integral_separation 时不积分。
     */
    alg_float_t integral_separation;

} PID_t;

void PID_Init(PID_t *pid,
              alg_float_t kp,
              alg_float_t ki,
              alg_float_t kd,
              alg_float_t out_min,
              alg_float_t out_max);

void PID_Reset(PID_t *pid);

void PID_SetTunings(PID_t *pid,
                    alg_float_t kp,
                    alg_float_t ki,
                    alg_float_t kd);

void PID_SetOutputLimits(PID_t *pid,
                         alg_float_t out_min,
                         alg_float_t out_max);

void PID_SetIntegralLimits(PID_t *pid,
                           alg_float_t integral_min,
                           alg_float_t integral_max);

void PID_SetDeadband(PID_t *pid,
                     alg_float_t deadband);

void PID_SetIntegralSeparation(PID_t *pid,
                               alg_float_t threshold);


/*
 * 位置式 PID
 * 适合：温控、速度闭环、角度闭环、位置闭环
 * output = Kp*e + Ki*∫e + Kd*de/dt
 */
alg_float_t PID_Position_Update(PID_t *pid,
                                alg_float_t target,
                                alg_float_t feedback,
                                alg_float_t dt);


/*
 * 固定周期增量式 PID
 * 适合：电机 PWM 调节、速度环
 *
 * 注意：
 * 这里的 ki、kd 建议直接使用离散化后的参数。
 * delta = Kp*(e-e1) + Ki*e + Kd*(e-2e1+e2)
 */
alg_float_t PID_Increment_Update(PID_t *pid,
                                 alg_float_t target,
                                 alg_float_t feedback);


/*
 * 可变周期增量式 PID
 * 适合：采样周期不是严格固定的场景
 */
alg_float_t PID_Increment_UpdateDt(PID_t *pid,
                                   alg_float_t target,
                                   alg_float_t feedback,
                                   alg_float_t dt);


/*
 * 串级 PID
 * outer：外环，例如角度环、位置环
 * inner：内环，例如速度环、电流环
 *
 * target_outer    ：外环目标
 * feedback_outer  ：外环反馈
 * feedback_inner  ：内环反馈
 *
 * 返回值：内环最终输出
 */
alg_float_t PID_Cascade_Update(PID_t *outer,
                               PID_t *inner,
                               alg_float_t target_outer,
                               alg_float_t feedback_outer,
                               alg_float_t feedback_inner,
                               alg_float_t dt);

#ifdef __cplusplus
}
#endif

#endif
