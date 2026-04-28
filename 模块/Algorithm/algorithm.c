#include "algorithm.h"

/* ============================
 * 内部工具函数
 * ============================ */

static alg_float_t alg_abs(alg_float_t x)
{
    return (x >= 0.0f) ? x : -x;
}

static alg_float_t alg_clamp(alg_float_t value,
                             alg_float_t min,
                             alg_float_t max)
{
    if (value > max)
    {
        return max;
    }

    if (value < min)
    {
        return min;
    }

    return value;
}

static alg_float_t alg_apply_deadband(alg_float_t value,
                                      alg_float_t deadband)
{
    if (deadband <= 0.0f)
    {
        return value;
    }

    if (alg_abs(value) < deadband)
    {
        return 0.0f;
    }

    return value;
}


/* ============================
 * 一维卡尔曼滤波
 * ============================ */

void Kalman1D_Init(Kalman1D_t *kf,
                   alg_float_t q,
                   alg_float_t r,
                   alg_float_t init_x,
                   alg_float_t init_p)
{
    if (kf == 0)
    {
        return;
    }

    kf->x = init_x;
    kf->p = init_p;
    kf->q = q;
    kf->r = r;
    kf->k = 0.0f;
}

void Kalman1D_Reset(Kalman1D_t *kf,
                    alg_float_t init_x,
                    alg_float_t init_p)
{
    if (kf == 0)
    {
        return;
    }

    kf->x = init_x;
    kf->p = init_p;
    kf->k = 0.0f;
}

alg_float_t Kalman1D_Update(Kalman1D_t *kf,
                            alg_float_t measurement)
{
    alg_float_t denominator;

    if (kf == 0)
    {
        return measurement;
    }

    /* 预测 */
    kf->p += kf->q;

    /* 计算卡尔曼增益 */
    denominator = kf->p + kf->r;

    if (alg_abs(denominator) < ALG_EPSILON)
    {
        return kf->x;
    }

    kf->k = kf->p / denominator;

    /* 更新估计值 */
    kf->x += kf->k * (measurement - kf->x);

    /* 更新误差协方差 */
    kf->p *= (1.0f - kf->k);

    return kf->x;
}


/* ============================
 * 姿态角卡尔曼滤波
 * ============================ */

void KalmanAngle_Init(KalmanAngle_t *kf,
                      alg_float_t q_angle,
                      alg_float_t q_bias,
                      alg_float_t r_measure,
                      alg_float_t init_angle)
{
    if (kf == 0)
    {
        return;
    }

    kf->angle = init_angle;
    kf->bias = 0.0f;
    kf->rate = 0.0f;

    kf->P00 = 0.0f;
    kf->P01 = 0.0f;
    kf->P10 = 0.0f;
    kf->P11 = 0.0f;

    kf->Q_angle = q_angle;
    kf->Q_bias = q_bias;
    kf->R_measure = r_measure;
}

void KalmanAngle_Reset(KalmanAngle_t *kf,
                       alg_float_t init_angle)
{
    if (kf == 0)
    {
        return;
    }

    kf->angle = init_angle;
    kf->bias = 0.0f;
    kf->rate = 0.0f;

    kf->P00 = 0.0f;
    kf->P01 = 0.0f;
    kf->P10 = 0.0f;
    kf->P11 = 0.0f;
}

alg_float_t KalmanAngle_Update(KalmanAngle_t *kf,
                               alg_float_t acc_angle,
                               alg_float_t gyro_rate,
                               alg_float_t dt)
{
    alg_float_t S;
    alg_float_t K0;
    alg_float_t K1;
    alg_float_t y;
    alg_float_t P00_temp;
    alg_float_t P01_temp;

    if (kf == 0)
    {
        return acc_angle;
    }

    if (dt <= ALG_EPSILON)
    {
        return kf->angle;
    }

    /*
     * 预测阶段
     * rate = gyro_rate - bias
     * angle = angle + dt * rate
     */
    kf->rate = gyro_rate - kf->bias;
    kf->angle += dt * kf->rate;

    /*
     * 更新误差协方差矩阵
     */
    kf->P00 += dt * (dt * kf->P11 - kf->P01 - kf->P10 + kf->Q_angle);
    kf->P01 -= dt * kf->P11;
    kf->P10 -= dt * kf->P11;
    kf->P11 += kf->Q_bias * dt;

    /*
     * 计算卡尔曼增益
     */
    S = kf->P00 + kf->R_measure;

    if (alg_abs(S) < ALG_EPSILON)
    {
        return kf->angle;
    }

    K0 = kf->P00 / S;
    K1 = kf->P10 / S;

    /*
     * 测量残差
     */
    y = acc_angle - kf->angle;

    /*
     * 更新角度和零偏
     */
    kf->angle += K0 * y;
    kf->bias += K1 * y;

    /*
     * 更新误差协方差
     */
    P00_temp = kf->P00;
    P01_temp = kf->P01;

    kf->P00 -= K0 * P00_temp;
    kf->P01 -= K0 * P01_temp;
    kf->P10 -= K1 * P00_temp;
    kf->P11 -= K1 * P01_temp;

    return kf->angle;
}


/* ============================
 * PID 基础接口
 * ============================ */

void PID_Init(PID_t *pid,
              alg_float_t kp,
              alg_float_t ki,
              alg_float_t kd,
              alg_float_t out_min,
              alg_float_t out_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->target = 0.0f;
    pid->feedback = 0.0f;

    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;

    pid->integral = 0.0f;
    pid->derivative = 0.0f;

    pid->output = 0.0f;
    pid->last_output = 0.0f;

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->integral_min = out_min;
    pid->integral_max = out_max;

    pid->deadband = 0.0f;
    pid->integral_separation = 0.0f;
}

void PID_Reset(PID_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->target = 0.0f;
    pid->feedback = 0.0f;

    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;

    pid->integral = 0.0f;
    pid->derivative = 0.0f;

    pid->output = 0.0f;
    pid->last_output = 0.0f;
}

void PID_SetTunings(PID_t *pid,
                    alg_float_t kp,
                    alg_float_t ki,
                    alg_float_t kd)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetOutputLimits(PID_t *pid,
                         alg_float_t out_min,
                         alg_float_t out_max)
{
    if (pid == 0)
    {
        return;
    }

    if (out_min > out_max)
    {
        return;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;

    pid->output = alg_clamp(pid->output, pid->out_min, pid->out_max);
    pid->last_output = alg_clamp(pid->last_output, pid->out_min, pid->out_max);
}

void PID_SetIntegralLimits(PID_t *pid,
                           alg_float_t integral_min,
                           alg_float_t integral_max)
{
    if (pid == 0)
    {
        return;
    }

    if (integral_min > integral_max)
    {
        return;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;

    pid->integral = alg_clamp(pid->integral,
                              pid->integral_min,
                              pid->integral_max);
}

void PID_SetDeadband(PID_t *pid,
                     alg_float_t deadband)
{
    if (pid == 0)
    {
        return;
    }

    if (deadband < 0.0f)
    {
        deadband = -deadband;
    }

    pid->deadband = deadband;
}

void PID_SetIntegralSeparation(PID_t *pid,
                               alg_float_t threshold)
{
    if (pid == 0)
    {
        return;
    }

    if (threshold < 0.0f)
    {
        threshold = -threshold;
    }

    pid->integral_separation = threshold;
}


/* ============================
 * 位置式 PID
 * ============================ */

alg_float_t PID_Position_Update(PID_t *pid,
                                alg_float_t target,
                                alg_float_t feedback,
                                alg_float_t dt)
{
    uint8_t allow_integral;

    if (pid == 0)
    {
        return 0.0f;
    }

    if (dt <= ALG_EPSILON)
    {
        return pid->output;
    }

    pid->target = target;
    pid->feedback = feedback;

    pid->error = target - feedback;
    pid->error = alg_apply_deadband(pid->error, pid->deadband);

    /*
     * 积分分离：
     * 阈值为 0 时关闭积分分离。
     */
    allow_integral = 1u;

    if (pid->integral_separation > 0.0f)
    {
        if (alg_abs(pid->error) > pid->integral_separation)
        {
            allow_integral = 0u;
        }
    }

    if (allow_integral)
    {
        pid->integral += pid->error * dt;
        pid->integral = alg_clamp(pid->integral,
                                  pid->integral_min,
                                  pid->integral_max);
    }

    pid->derivative = (pid->error - pid->last_error) / dt;

    pid->output = pid->kp * pid->error
                + pid->ki * pid->integral
                + pid->kd * pid->derivative;

    pid->output = alg_clamp(pid->output,
                            pid->out_min,
                            pid->out_max);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;
    pid->last_output = pid->output;

    return pid->output;
}


/* ============================
 * 固定周期增量式 PID
 * ============================ */

alg_float_t PID_Increment_Update(PID_t *pid,
                                 alg_float_t target,
                                 alg_float_t feedback)
{
    alg_float_t delta;

    if (pid == 0)
    {
        return 0.0f;
    }

    pid->target = target;
    pid->feedback = feedback;

    pid->error = target - feedback;
    pid->error = alg_apply_deadband(pid->error, pid->deadband);

    delta = pid->kp * (pid->error - pid->last_error)
          + pid->ki * pid->error
          + pid->kd * (pid->error - 2.0f * pid->last_error + pid->prev_error);

    pid->output = pid->last_output + delta;

    pid->output = alg_clamp(pid->output,
                            pid->out_min,
                            pid->out_max);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;
    pid->last_output = pid->output;

    return pid->output;
}


/* ============================
 * 可变周期增量式 PID
 * ============================ */

alg_float_t PID_Increment_UpdateDt(PID_t *pid,
                                   alg_float_t target,
                                   alg_float_t feedback,
                                   alg_float_t dt)
{
    alg_float_t delta;

    if (pid == 0)
    {
        return 0.0f;
    }

    if (dt <= ALG_EPSILON)
    {
        return pid->output;
    }

    pid->target = target;
    pid->feedback = feedback;

    pid->error = target - feedback;
    pid->error = alg_apply_deadband(pid->error, pid->deadband);

    delta = pid->kp * (pid->error - pid->last_error)
          + pid->ki * pid->error * dt
          + pid->kd * (pid->error - 2.0f * pid->last_error + pid->prev_error) / dt;

    pid->output = pid->last_output + delta;

    pid->output = alg_clamp(pid->output,
                            pid->out_min,
                            pid->out_max);

    pid->prev_error = pid->last_error;
    pid->last_error = pid->error;
    pid->last_output = pid->output;

    return pid->output;
}


/* ============================
 * 串级 PID
 * ============================ */

alg_float_t PID_Cascade_Update(PID_t *outer,
                               PID_t *inner,
                               alg_float_t target_outer,
                               alg_float_t feedback_outer,
                               alg_float_t feedback_inner,
                               alg_float_t dt)
{
    alg_float_t inner_target;
    alg_float_t final_output;

    if ((outer == 0) || (inner == 0))
    {
        return 0.0f;
    }

    /*
     * 外环输出作为内环目标值
     */
    inner_target = PID_Position_Update(outer,
                                       target_outer,
                                       feedback_outer,
                                       dt);

    /*
     * 内环根据外环输出继续闭环控制
     */
    final_output = PID_Position_Update(inner,
                                       inner_target,
                                       feedback_inner,
                                       dt);

    return final_output;
}
