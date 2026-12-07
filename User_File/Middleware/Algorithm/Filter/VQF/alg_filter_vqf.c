/**
 * @file alg_filter_vqf.c
 * @author zzm
 * @brief VQF姿态滤波器
 * @version 1.0
 * @date 2026-08-12
 *
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 * SPDX-FileCopyrightText: 2026 zzm
 * SPDX-License-Identifier: MIT
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_vqf.h"

#include <math.h>

static void Calculate_Coefficient(Struct_Filter_VQF *self);
static void Update_Bias(Struct_Filter_VQF *self, Struct_Vec3_f32 accel_earth);
static bool Vector_Is_Valid(Struct_Vec3_f32 vector);
static Struct_Quaternion_f32 Normalize_Quaternion(
    Struct_Quaternion_f32 quaternion);
static void Calculate_Filter_Coefficient(float tau,
                                         float d_t,
                                         double b[3],
                                         double a[2]);
static void Reset_Filter_State(uint32_t length,
                               double state[]);
static void Filter_Vector(const float input[],
                          uint32_t length,
                          float tau,
                          float d_t,
                          const double b[3],
                          const double a[2],
                          double state[],
                          float output[]);
static bool Inverse_Matrix_3x3(
    Struct_Mat3_f32 input,
    Struct_Mat3_f32 *output);

static Struct_Mat3_f32 diagonal(float value)
{
    Struct_Mat3_f32 m = {{value, 0, 0, 0, value, 0, 0, 0, value}};
    return m;
}

static Struct_Vec3_f32 vec3_sub(Struct_Vec3_f32 a, Struct_Vec3_f32 b)
{
    for (size_t i = 0; i < 3; ++i)
    {
        a.Data[i] -= b.Data[i];
    }
    return a;
}

static Struct_Mat3_f32 mat3_transpose(Struct_Mat3_f32 a)
{
    Struct_Mat3_f32 result;
    for (size_t i = 0; i < 3; ++i)
    {
        for (size_t j = 0; j < 3; ++j)
        {
            result.Data[3 * i + j] = a.Data[3 * j + i];
        }
    }
    return result;
}

static Struct_Mat3_f32 mat3_mul(Struct_Mat3_f32 a, Struct_Mat3_f32 b)
{
    Struct_Mat3_f32 result = {{0}};
    for (size_t i = 0; i < 3; ++i)
    {
        for (size_t k = 0; k < 3; ++k)
        {
            for (size_t j = 0; j < 3; ++j)
            {
                result.Data[3 * i + j] += a.Data[3 * i + k] * b.Data[3 * k + j];
            }
        }
    }
    return result;
}

static bool parameter_is_zero(const Struct_VQF_Parameter *p)
{
    return p->Tau_Accel == 0.0f &&
           !p->Motion_Bias_Estimation_Enable &&
           !p->Rest_Bias_Estimation_Enable &&
           p->Bias_Sigma_Init_Deg_S == 0.0f &&
           p->Bias_Forgetting_Time == 0.0f &&
           p->Bias_Clip_Deg_S == 0.0f &&
           p->Bias_Sigma_Motion_Deg_S == 0.0f &&
           p->Bias_Vertical_Forgetting_Factor == 0.0f &&
           p->Bias_Sigma_Rest_Deg_S == 0.0f &&
           p->Rest_Min_Time == 0.0f &&
           p->Rest_Filter_Tau == 0.0f &&
           p->Rest_Threshold_Gyro_Deg_S == 0.0f &&
           p->Rest_Threshold_Accel == 0.0f;
}

void VQF_Parameter_Default(Struct_VQF_Parameter *param)
{
    *param = (Struct_VQF_Parameter){
        .Tau_Accel = 3.0f,
        .Motion_Bias_Estimation_Enable = true,
        .Rest_Bias_Estimation_Enable = true,
        .Bias_Sigma_Init_Deg_S = 0.5f,
        .Bias_Forgetting_Time = 100.0f,
        .Bias_Clip_Deg_S = 2.0f,
        .Bias_Sigma_Motion_Deg_S = 0.1f,
        .Bias_Vertical_Forgetting_Factor = 0.0001f,
        .Bias_Sigma_Rest_Deg_S = 0.03f,
        .Rest_Min_Time = 1.5f,
        .Rest_Filter_Tau = 0.5f,
        .Rest_Threshold_Gyro_Deg_S = 2.0f,
        .Rest_Threshold_Accel = 0.5f,
    };
}

/**
 * @brief 初始化VQF
 *
 * @param parameter VQF参数
 * @param gyro_d_t 陀螺仪采样周期, 单位s
 * @param accel_d_t 加速度计采样周期, 单位s
 */
void Filter_VQF_Init(Struct_Filter_VQF *self, const Struct_VQF_Parameter *parameter,
                     float gyro_d_t,
                     float accel_d_t)
{
    if (parameter != NULL && !parameter_is_zero(parameter))
    {
        self->Parameter = *parameter;
    }
    else
    {
        VQF_Parameter_Default(&self->Parameter);
    }
    self->Gyro_D_T = gyro_d_t;
    self->Accel_D_T = accel_d_t;

    if (self->Parameter.Tau_Accel <= 0.0f)
    {
        self->Parameter.Tau_Accel = 3.0f;
    }
    if (self->Parameter.Rest_Filter_Tau <= 0.0f)
    {
        self->Parameter.Rest_Filter_Tau = 0.5f;
    }
    if (self->Parameter.Bias_Forgetting_Time <= 0.0f)
    {
        self->Parameter.Bias_Forgetting_Time = 100.0f;
    }
    if (Basic_Math_Is_Invalid_Float(self->Gyro_D_T) || self->Gyro_D_T <= 0.0f)
    {
        self->Gyro_D_T = 0.0005f;
    }
    if (Basic_Math_Is_Invalid_Float(self->Accel_D_T) || self->Accel_D_T <= 0.0f)
    {
        self->Accel_D_T = self->Gyro_D_T;
    }

    Calculate_Coefficient(self);
    Filter_VQF_Reset(self);
    self->Initialized_Flag = true;
}

/**
 * @brief 复位VQF状态
 */
void Filter_VQF_Reset(Struct_Filter_VQF *self)
{
    self->Gyro_Quaternion = Quaternion_Identity();
    self->Accel_Quaternion = Quaternion_Identity();

    self->Last_Accel_Low_Pass = (Struct_Vec3_f32){{0}};
    Reset_Filter_State(3U, self->Accel_Low_Pass_State);
    self->Last_Accel_Correction_Rate = 0.0f;

    self->Bias_Estimate = (Struct_Vec3_f32){{0}};
    self->Bias_Covariance = diagonal(self->Bias_Covariance_Init);
    Reset_Filter_State(9U, self->Motion_Rotation_Low_Pass_State);
    Reset_Filter_State(2U, self->Motion_Bias_Low_Pass_State);

    self->Rest_Detected = false;
    self->Rest_Time = 0.0f;
    self->Rest_Gyro_Squared_Deviation = 0.0f;
    self->Rest_Accel_Squared_Deviation = 0.0f;
    self->Rest_Last_Gyro_Low_Pass = (Struct_Vec3_f32){{0}};
    self->Rest_Last_Accel_Low_Pass = (Struct_Vec3_f32){{0}};
    Reset_Filter_State(3U, self->Rest_Gyro_Low_Pass_State);
    Reset_Filter_State(3U, self->Rest_Accel_Low_Pass_State);

    self->Last_Corrected_Gyro = (Struct_Vec3_f32){{0}};
}

/**
 * @brief 更新陀螺仪数据
 * @details 当启用静止零偏估计时，先经时间常数 \f$\tau_{\mathrm{rest}}\f$ 的二阶低通得到 \f$\bar{\boldsymbol{\omega}}_k\f$，
 * 计算高频偏差平方 \f$d_{\omega,k}^2 = \lVert \boldsymbol{\omega}_{\mathrm{raw},k} - \bar{\boldsymbol{\omega}}_k \rVert_2^2\f$，
 * 若 \f$d_{\omega,k}^2 \ge \theta_{\omega,\mathrm{th}}^2\f$ 或 \f$\max_i \lvert \bar{\omega}_{k,i} \rvert > b_{\mathrm{clip}}\f$ 则清零静止计时。
 * 随后扣除零偏 \f$\boldsymbol{\omega}_k = \boldsymbol{\omega}_{\mathrm{raw},k} - \hat{\mathbf{b}}_{k-1}\f$，
 * 当 \f$\lVert \boldsymbol{\omega}_k \rVert > 10^{-9}\f$ 时以 \f$\theta_k = \lVert \boldsymbol{\omega}_k \rVert \Delta t_g\f$ 执行精确指数映射积分：
 * \f[
 * \begin{aligned}
 * \Delta q_g &= \left(\cos\frac{\theta_k}{2},\; \frac{\sin(\theta_k / 2)}{\lVert \boldsymbol{\omega}_k \rVert}\boldsymbol{\omega}_k\right) \\
 * q_{g,k} &= \frac{q_{g,k-1} \otimes \Delta q_g}{\lVert q_{g,k-1} \otimes \Delta q_g \rVert}
 * \end{aligned}
 * \f]
 *
 * @param gyro 固定误差校正后的角速度, 单位rad/s
 */
void Filter_VQF_Update_Gyro(Struct_Filter_VQF *self, Struct_Vec3_f32 gyro)
{
    if (!self->Initialized_Flag || !Vector_Is_Valid(gyro))
    {
        return;
    }

    if (self->Parameter.Rest_Bias_Estimation_Enable)
    {
        float gyro_sample[3] = {gyro.Data[0], gyro.Data[1], gyro.Data[2]};
        float gyro_low_pass[3] = {0};
        Filter_Vector(gyro_sample,
                      3U,
                      self->Parameter.Rest_Filter_Tau,
                      self->Gyro_D_T,
                      self->Rest_Gyro_Low_Pass_B,
                      self->Rest_Gyro_Low_Pass_A,
                      self->Rest_Gyro_Low_Pass_State,
                      gyro_low_pass);

        for (uint32_t i = 0U; i < 3U; i++)
        {
            self->Rest_Last_Gyro_Low_Pass.Data[i] = gyro_low_pass[i];
        }

        const Struct_Vec3_f32 deviation = vec3_sub(gyro, self->Rest_Last_Gyro_Low_Pass);
        self->Rest_Gyro_Squared_Deviation = deviation.Data[0] * deviation.Data[0] +
                                            deviation.Data[1] * deviation.Data[1] +
                                            deviation.Data[2] * deviation.Data[2];

        const float gyro_threshold = self->Parameter.Rest_Threshold_Gyro_Deg_S * PI / 180.0f;
        const float bias_clip = self->Parameter.Bias_Clip_Deg_S * PI / 180.0f;
        if (self->Rest_Gyro_Squared_Deviation >= gyro_threshold * gyro_threshold ||
            fabsf(self->Rest_Last_Gyro_Low_Pass.Data[0]) > bias_clip ||
            fabsf(self->Rest_Last_Gyro_Low_Pass.Data[1]) > bias_clip ||
            fabsf(self->Rest_Last_Gyro_Low_Pass.Data[2]) > bias_clip)
        {
            self->Rest_Time = 0.0f;
            self->Rest_Detected = false;
        }
    }

    self->Last_Corrected_Gyro = vec3_sub(gyro, self->Bias_Estimate);
    const float gyro_norm = Vec3_Norm(self->Last_Corrected_Gyro);
    const float angle = gyro_norm * self->Gyro_D_T;
    if (gyro_norm > 1.0e-9f)
    {
        const float scalar = cosf(0.5f * angle);
        const float vector_scale = sinf(0.5f * angle) / gyro_norm;
        const Struct_Quaternion_f32 gyro_step = Quaternion_Create(
            scalar,
            vector_scale * self->Last_Corrected_Gyro.Data[0],
            vector_scale * self->Last_Corrected_Gyro.Data[1],
            vector_scale * self->Last_Corrected_Gyro.Data[2]);
        self->Gyro_Quaternion = Normalize_Quaternion(Quaternion_Mul(self->Gyro_Quaternion, gyro_step));
    }
}

/**
 * @brief 更新加速度计数据
 * @details 1. 静止检测：计算 \f$d_{a,k}^2 = \lVert \mathbf{a}_k - \bar{\mathbf{a}}_k \rVert_2^2\f$，
 * 低于门限 \f$a_{\mathrm{th}}^2\f$ 时累计 \f$t_{\mathrm{rest}} \leftarrow t_{\mathrm{rest}} + \Delta t_a\f$，
 * 达到 \f$T_{\mathrm{rest,min}}\f$ 即判定静止。
 *
 * 2. 惯性系低通与最短弧倾角校正：
 * \f[
 * \begin{aligned}
 * \bar{\mathbf{a}}_{I,k} &= \mathrm{LPF}_{\tau_a}\bigl(R(q_g)\mathbf{a}_k\bigr), \qquad
 * \hat{\mathbf{a}}_{E,k} = \frac{R(q_a)\bar{\mathbf{a}}_{I,k}}{\lVert R(q_a)\bar{\mathbf{a}}_{I,k} \rVert_2} \\
 * q_w &= \sqrt{\mathrm{clip}\!\left(\frac{a_{E,z} + 1}{2},\, 0,\, 1\right)} \\
 * \Delta q_a &= \begin{cases}
 * \left(q_w,\; \dfrac{a_{E,y}}{2 q_w},\; -\dfrac{a_{E,x}}{2 q_w},\; 0\right), & q_w > 10^{-6} \\[8pt]
 * (0,\; 1,\; 0,\; 0), & q_w \le 10^{-6}
 * \end{cases} \\
 * q_{a,k} &= \frac{\Delta q_a \otimes q_{a,k-1}}{\lVert \Delta q_a \otimes q_{a,k-1} \rVert}, \qquad
 * \omega_{\mathrm{corr},k} = \frac{\arccos\bigl(\mathrm{clip}(a_{E,z}, -1, 1)\bigr)}{\Delta t_a}
 * \end{aligned}
 * \f]
 *
 * @param accel 加速度, 单位m/s^2
 */
void Filter_VQF_Update_Accel(Struct_Filter_VQF *self, Struct_Vec3_f32 accel)
{
    if (!self->Initialized_Flag || !Vector_Is_Valid(accel) || Vec3_Norm(accel) <= 1.0e-9f)
    {
        return;
    }

    if (self->Parameter.Rest_Bias_Estimation_Enable)
    {
        float accel_sample[3] = {accel.Data[0], accel.Data[1], accel.Data[2]};
        float accel_low_pass[3] = {0};
        Filter_Vector(accel_sample,
                      3U,
                      self->Parameter.Rest_Filter_Tau,
                      self->Accel_D_T,
                      self->Rest_Accel_Low_Pass_B,
                      self->Rest_Accel_Low_Pass_A,
                      self->Rest_Accel_Low_Pass_State,
                      accel_low_pass);

        for (uint32_t i = 0U; i < 3U; i++)
        {
            self->Rest_Last_Accel_Low_Pass.Data[i] = accel_low_pass[i];
        }

        const Struct_Vec3_f32 deviation = vec3_sub(accel, self->Rest_Last_Accel_Low_Pass);
        self->Rest_Accel_Squared_Deviation = deviation.Data[0] * deviation.Data[0] +
                                             deviation.Data[1] * deviation.Data[1] +
                                             deviation.Data[2] * deviation.Data[2];

        if (self->Rest_Accel_Squared_Deviation >=
            self->Parameter.Rest_Threshold_Accel * self->Parameter.Rest_Threshold_Accel)
        {
            self->Rest_Time = 0.0f;
            self->Rest_Detected = false;
        }
        else
        {
            self->Rest_Time += (double) self->Accel_D_T;
            if (self->Rest_Time >= (double) self->Parameter.Rest_Min_Time)
            {
                self->Rest_Detected = true;
            }
        }
    }

    const Struct_Vec3_f32 accel_gyro_earth =
        Quaternion_Rotate_Vector(self->Gyro_Quaternion, accel);
    float accel_earth_input[3] = {
        accel_gyro_earth.Data[0],
        accel_gyro_earth.Data[1],
        accel_gyro_earth.Data[2]};
    float accel_earth_low_pass[3] = {0};
    Filter_Vector(accel_earth_input,
                  3U,
                  self->Parameter.Tau_Accel,
                  self->Accel_D_T,
                  self->Accel_Low_Pass_B,
                  self->Accel_Low_Pass_A,
                  self->Accel_Low_Pass_State,
                  accel_earth_low_pass);
    for (uint32_t i = 0U; i < 3U; i++)
    {
        self->Last_Accel_Low_Pass.Data[i] = accel_earth_low_pass[i];
    }

    Struct_Vec3_f32 accel_earth =
        Quaternion_Rotate_Vector(self->Accel_Quaternion, self->Last_Accel_Low_Pass);
    const float accel_norm = Vec3_Norm(accel_earth);
    if (!isfinite(accel_norm) || accel_norm <= 1.0e-9f)
    {
        self->Last_Accel_Correction_Rate = 0.0f;
        return;
    }
    for (size_t i = 0; i < 3; ++i)
    {
        accel_earth.Data[i] /= accel_norm;
    }

    const float quaternion_real = sqrtf(Basic_Math_Constrain_f32(
        0.5f * (accel_earth.Data[2] + 1.0f), 0.0f, 1.0f));
    Struct_Quaternion_f32 accel_correction;
    if (quaternion_real > 1.0e-6f)
    {
        accel_correction.Data[0] = quaternion_real;
        accel_correction.Data[1] = 0.5f * accel_earth.Data[1] / quaternion_real;
        accel_correction.Data[2] = -0.5f * accel_earth.Data[0] / quaternion_real;
        accel_correction.Data[3] = 0.0f;
    }
    else
    {
        accel_correction = Quaternion_Create(0.0f, 1.0f, 0.0f, 0.0f);
    }
    self->Accel_Quaternion = Normalize_Quaternion(Quaternion_Mul(accel_correction, self->Accel_Quaternion));

    self->Last_Accel_Correction_Rate =
        acosf(Basic_Math_Constrain_f32(accel_earth.Data[2], -1.0f, 1.0f)) / self->Accel_D_T;

    Update_Bias(self, accel_earth);
}

/**
 * @brief 设置陀螺仪零偏估计
 *
 * @param bias 零偏, 单位rad/s
 * @param sigma 零偏标准差, 单位rad/s, 小于等于0时保持原协方差
 */
void Filter_VQF_Set_Bias_Estimate(Struct_Filter_VQF *self, Struct_Vec3_f32 bias,
                                  float sigma)
{
    if (!Vector_Is_Valid(bias))
    {
        return;
    }

    const float bias_clip = self->Parameter.Bias_Clip_Deg_S * PI / 180.0f;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        self->Bias_Estimate.Data[i] = Basic_Math_Constrain_f32(bias.Data[i], -bias_clip, bias_clip);
    }

    if (sigma > 0.0f && !Basic_Math_Is_Invalid_Float(sigma))
    {
        const float sigma_internal = sigma * 180.0f * 100.0f / PI;
        self->Bias_Covariance = diagonal(sigma_internal * sigma_internal);
    }
}

/**
 * @brief 设置运动和静止零偏估计开关
 */
void Filter_VQF_Set_Bias_Estimation_Enable(Struct_Filter_VQF *self, bool motion_enable,
                                           bool rest_enable)
{
    const bool motion_changed =
        self->Parameter.Motion_Bias_Estimation_Enable != motion_enable;
    const bool rest_changed =
        self->Parameter.Rest_Bias_Estimation_Enable != rest_enable;
    self->Parameter.Motion_Bias_Estimation_Enable = motion_enable;
    self->Parameter.Rest_Bias_Estimation_Enable = rest_enable;

    if (motion_changed)
    {
        Reset_Filter_State(9U, self->Motion_Rotation_Low_Pass_State);
        Reset_Filter_State(2U, self->Motion_Bias_Low_Pass_State);
    }
    if (rest_changed)
    {
        self->Rest_Detected = false;
        self->Rest_Time = 0.0f;
        self->Rest_Gyro_Squared_Deviation = 0.0f;
        self->Rest_Accel_Squared_Deviation = 0.0f;
        Reset_Filter_State(3U, self->Rest_Gyro_Low_Pass_State);
        Reset_Filter_State(3U, self->Rest_Accel_Low_Pass_State);
    }
}

/**
 * @brief 获取陀螺仪零偏标准差上界
 * @details 以 \f$P_b\f$ 的无穷范数 \f$\lVert P_b \rVert_\infty = \max_{i \in \{0,1,2\}} \sum_{j=0}^{2} \lvert (P_b)_{ij} \rvert\f$
 * 作为最大特征值上界，并从 \f$0.01\,^\circ/\mathrm{s}\f$ 换算回 \f$\mathrm{rad/s}\f$：
 * \f[
 * \sigma_b = \frac{\pi}{18000}\sqrt{\mathrm{clip}\!\left(\lVert P_b \rVert_\infty,\, 0,\, P_0\right)}
 * \f]
 *
 * @return float 标准差, 单位rad/s
 */
float Filter_VQF_Get_Bias_Sigma(const Struct_Filter_VQF *self)
{
    const float row_sum_0 = fabsf(self->Bias_Covariance.Data[0]) +
                            fabsf(self->Bias_Covariance.Data[1]) +
                            fabsf(self->Bias_Covariance.Data[2]);
    const float row_sum_1 = fabsf(self->Bias_Covariance.Data[3]) +
                            fabsf(self->Bias_Covariance.Data[4]) +
                            fabsf(self->Bias_Covariance.Data[5]);
    const float row_sum_2 = fabsf(self->Bias_Covariance.Data[6]) +
                            fabsf(self->Bias_Covariance.Data[7]) +
                            fabsf(self->Bias_Covariance.Data[8]);
    const float covariance = Basic_Math_Constrain_f32(
        fmaxf(row_sum_0, fmaxf(row_sum_1, row_sum_2)),
        0.0f,
        self->Bias_Covariance_Init);
    return (sqrtf(covariance) * PI / (100.0f * 180.0f));
}

/**
 * @brief 计算VQF固定系数
 * @details 零偏卡尔曼滤波器内部方差以 \f$(0.01\,^\circ/\mathrm{s})^2\f$ 为缩放单位：
 * \f[
 * \begin{aligned}
 * P_0 &= (100\,\sigma_{\mathrm{init}})^2, \qquad
 * \sigma_w^2 = \frac{100\,\Delta t_a}{T_{\mathrm{forget}}} \\
 * v_m &= (100\,\sigma_{\mathrm{motion}})^2, \qquad
 * R_m = \frac{v_m^2}{\sigma_w^2} + v_m, \qquad
 * R_v = \frac{R_m}{\max(f_v,\, 10^{-10})} \\
 * v_r &= (100\,\sigma_{\mathrm{rest}})^2, \qquad
 * R_r = \frac{v_r^2}{\sigma_w^2} + v_r
 * \end{aligned}
 * \f]
 */
static void Calculate_Coefficient(Struct_Filter_VQF *self)
{
    Calculate_Filter_Coefficient(self->Parameter.Tau_Accel,
                                 self->Accel_D_T,
                                 self->Accel_Low_Pass_B,
                                 self->Accel_Low_Pass_A);
    Calculate_Filter_Coefficient(self->Parameter.Rest_Filter_Tau,
                                 self->Gyro_D_T,
                                 self->Rest_Gyro_Low_Pass_B,
                                 self->Rest_Gyro_Low_Pass_A);
    Calculate_Filter_Coefficient(self->Parameter.Rest_Filter_Tau,
                                 self->Accel_D_T,
                                 self->Rest_Accel_Low_Pass_B,
                                 self->Rest_Accel_Low_Pass_A);

    const float bias_sigma_init = self->Parameter.Bias_Sigma_Init_Deg_S * 100.0f;
    self->Bias_Covariance_Init = bias_sigma_init * bias_sigma_init;
    self->Bias_Process_Noise = 100.0f * self->Accel_D_T / self->Parameter.Bias_Forgetting_Time;

    const float motion_covariance =
        self->Parameter.Bias_Sigma_Motion_Deg_S * self->Parameter.Bias_Sigma_Motion_Deg_S * 10000.0f;
    self->Bias_Motion_Noise = motion_covariance * motion_covariance / self->Bias_Process_Noise +
                              motion_covariance;
    self->Bias_Vertical_Noise = self->Bias_Motion_Noise /
                                fmaxf(self->Parameter.Bias_Vertical_Forgetting_Factor, 1.0e-10f);

    const float rest_covariance =
        self->Parameter.Bias_Sigma_Rest_Deg_S * self->Parameter.Bias_Sigma_Rest_Deg_S * 10000.0f;
    self->Bias_Rest_Noise = rest_covariance * rest_covariance / self->Bias_Process_Noise +
                            rest_covariance;
}

/**
 * @brief 更新陀螺仪零偏估计
 * @details 令 \f$R_{6\mathrm{D}} = R(q_{6\mathrm{D}})\f$，经时间常数 \f$\tau_a\f$ 的二阶低通得到
 * \f$\bar{R} = \mathrm{LPF}_{\tau_a}(R_{6\mathrm{D}})\f$ 与
 * \f$\bar{\mathbf{b}}_{E,xy} = \mathrm{LPF}_{\tau_a}\!\bigl((R_{6\mathrm{D}}\hat{\mathbf{b}})_{x,y}\bigr)\f$。
 * 观测模型按运行模式分支：
 * \f[
 * (H,\, \mathbf{e},\, R) = \begin{cases}
 * \Bigl(I_3,\; \bar{\boldsymbol{\omega}}_k - \hat{\mathbf{b}},\; \mathrm{diag}(R_r, R_r, R_r)\Bigr), & \mathrm{Rest} \\[10pt]
 * \left(\bar{R},\; \begin{bmatrix} -\dfrac{a_{E,y}}{\Delta t_a} + \bar{b}_{E,x} \\ \dfrac{a_{E,x}}{\Delta t_a} + \bar{b}_{E,y} \\ 0 \end{bmatrix} - \bar{R}\hat{\mathbf{b}},\; \mathrm{diag}(R_m, R_m, R_v)\right), & \mathrm{Motion}
 * \end{cases}
 * \f]
 * 对满足 \f$(P_b)_{ii} < P_0\f$ 的对角元累加过程噪声 \f$\sigma_w^2\f$ 后，执行限幅创新卡尔曼更新：
 * \f[
 * \begin{aligned}
 * \tilde{\mathbf{e}} &= \mathrm{clip}(\mathbf{e}, -b_{\mathrm{clip}}, b_{\mathrm{clip}}) \\
 * K &= P_b H^\top (H P_b H^\top + R)^{-1} \\
 * \hat{\mathbf{b}} &\leftarrow \mathrm{clip}\bigl(\hat{\mathbf{b}} + K\tilde{\mathbf{e}}, -b_{\mathrm{clip}}, b_{\mathrm{clip}}\bigr) \\
 * P_b &\leftarrow P_b - K H P_b
 * \end{aligned}
 * \f]
 *
 * @param accel_earth 归一化后的地理系加速度
 */
static void Update_Bias(Struct_Filter_VQF *self, Struct_Vec3_f32 accel_earth)
{
    if (!self->Parameter.Motion_Bias_Estimation_Enable &&
        !self->Parameter.Rest_Bias_Estimation_Enable)
    {
        return;
    }

    const Struct_Mat3_f32 rotation_now =
        Quaternion_To_Rotation_Matrix(Filter_VQF_Get_Quaternion_6D(self));
    Struct_Vec2_f32 bias_earth_xy;
    bias_earth_xy.Data[0] = rotation_now.Data[0] * self->Bias_Estimate.Data[0] +
                            rotation_now.Data[1] * self->Bias_Estimate.Data[1] +
                            rotation_now.Data[2] * self->Bias_Estimate.Data[2];
    bias_earth_xy.Data[1] = rotation_now.Data[3] * self->Bias_Estimate.Data[0] +
                            rotation_now.Data[4] * self->Bias_Estimate.Data[1] +
                            rotation_now.Data[5] * self->Bias_Estimate.Data[2];

    float rotation_input[9] = {0};
    float rotation_low_pass[9] = {0};
    for (uint32_t row = 0U; row < 3U; row++)
    {
        for (uint32_t column = 0U; column < 3U; column++)
        {
            rotation_input[row * 3U + column] = rotation_now.Data[3 * row + column];
        }
    }
    Filter_Vector(rotation_input,
                  9U,
                  self->Parameter.Tau_Accel,
                  self->Accel_D_T,
                  self->Accel_Low_Pass_B,
                  self->Accel_Low_Pass_A,
                  self->Motion_Rotation_Low_Pass_State,
                  rotation_low_pass);

    float bias_input[2] = {bias_earth_xy.Data[0], bias_earth_xy.Data[1]};
    float bias_low_pass[2] = {0};
    Filter_Vector(bias_input,
                  2U,
                  self->Parameter.Tau_Accel,
                  self->Accel_D_T,
                  self->Accel_Low_Pass_B,
                  self->Accel_Low_Pass_A,
                  self->Motion_Bias_Low_Pass_State,
                  bias_low_pass);

    Struct_Mat3_f32 measurement_matrix;
    for (uint32_t row = 0U; row < 3U; row++)
    {
        for (uint32_t column = 0U; column < 3U; column++)
        {
            measurement_matrix.Data[3 * row + column] = rotation_low_pass[row * 3U + column];
        }
    }

    Struct_Vec3_f32 error;
    Struct_Vec3_f32 measurement_noise;
    bool update_enable = false;
    if (self->Rest_Detected && self->Parameter.Rest_Bias_Estimation_Enable)
    {
        measurement_matrix = Mat3_Identity();
        error = vec3_sub(self->Rest_Last_Gyro_Low_Pass, self->Bias_Estimate);
        measurement_noise.Data[0] = self->Bias_Rest_Noise;
        measurement_noise.Data[1] = self->Bias_Rest_Noise;
        measurement_noise.Data[2] = self->Bias_Rest_Noise;
        update_enable = true;
    }
    else if (self->Parameter.Motion_Bias_Estimation_Enable)
    {
        const Struct_Vec3_f32 predicted_bias = Mat3_Mul_Vector(measurement_matrix, self->Bias_Estimate);
        error.Data[0] = -accel_earth.Data[1] / self->Accel_D_T +
                        bias_low_pass[0] - predicted_bias.Data[0];
        error.Data[1] = accel_earth.Data[0] / self->Accel_D_T +
                        bias_low_pass[1] - predicted_bias.Data[1];
        error.Data[2] = -predicted_bias.Data[2];
        measurement_noise.Data[0] = self->Bias_Motion_Noise;
        measurement_noise.Data[1] = self->Bias_Motion_Noise;
        measurement_noise.Data[2] = self->Bias_Vertical_Noise;
        update_enable = true;
    }

    for (uint32_t i = 0U; i < 3U; i++)
    {
        if (self->Bias_Covariance.Data[3 * i + i] < self->Bias_Covariance_Init)
        {
            self->Bias_Covariance.Data[3 * i + i] += self->Bias_Process_Noise;
        }
    }

    if (!update_enable)
    {
        return;
    }

    const float bias_clip = self->Parameter.Bias_Clip_Deg_S * PI / 180.0f;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        error.Data[i] = Basic_Math_Constrain_f32(error.Data[i], -bias_clip, bias_clip);
    }

    Struct_Mat3_f32 covariance_measurement_transpose =
        mat3_mul(self->Bias_Covariance, mat3_transpose(measurement_matrix));
    Struct_Mat3_f32 innovation_covariance =
        mat3_mul(measurement_matrix, covariance_measurement_transpose);
    innovation_covariance.Data[0] += measurement_noise.Data[0];
    innovation_covariance.Data[4] += measurement_noise.Data[1];
    innovation_covariance.Data[8] += measurement_noise.Data[2];

    Struct_Mat3_f32 innovation_covariance_inverse;
    if (!Inverse_Matrix_3x3(innovation_covariance, &innovation_covariance_inverse))
    {
        return;
    }

    Struct_Mat3_f32 gain =
        mat3_mul(covariance_measurement_transpose, innovation_covariance_inverse);
    const Struct_Vec3_f32 correction = Mat3_Mul_Vector(gain, error);
    for (size_t i = 0; i < 3; ++i)
    {
        self->Bias_Estimate.Data[i] += correction.Data[i];
    }
    const Struct_Mat3_f32 reduction = mat3_mul(mat3_mul(gain, measurement_matrix), self->Bias_Covariance);
    for (size_t i = 0; i < 9; ++i)
    {
        self->Bias_Covariance.Data[i] -= reduction.Data[i];
    }

    for (uint32_t i = 0U; i < 3U; i++)
    {
        self->Bias_Estimate.Data[i] = Basic_Math_Constrain_f32(
            self->Bias_Estimate.Data[i], -bias_clip, bias_clip);
    }
}

/**
 * @brief 检查三维向量是否有效
 */
static bool Vector_Is_Valid(Struct_Vec3_f32 vector)
{
    return (!Basic_Math_Is_Invalid_Float(vector.Data[0]) &&
            !Basic_Math_Is_Invalid_Float(vector.Data[1]) &&
            !Basic_Math_Is_Invalid_Float(vector.Data[2]));
}

/**
 * @brief 归一化四元数
 */
static Struct_Quaternion_f32 Normalize_Quaternion(
    Struct_Quaternion_f32 quaternion)
{
    const float modulus = Quaternion_Norm(quaternion);
    if (modulus <= 1.0e-9f || Basic_Math_Is_Invalid_Float(modulus))
    {
        return (Quaternion_Identity());
    }
    for (size_t i = 0; i < 4; ++i)
    {
        quaternion.Data[i] /= modulus;
    }
    return quaternion;
}

/**
 * @brief 计算二阶Butterworth低通滤波器系数
 * @details 当 \f$\tau < 0.5\Delta t\f$ 时置为旁路（\f$b_0=1,\; b_1=b_2=a_1=a_2=0\f$）；
 * 否则按双线性变换预畸变设计二阶 Butterworth 传递函数
 * \f$H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}\f$
 * （数组中 \f$a[0] = a_1,\; a[1] = a_2\f$）：
 * \f[
 * \begin{aligned}
 * f_c &= \frac{\sqrt{2}}{2\pi\tau}, \qquad K = \tan(\pi f_c \Delta t), \qquad D = K^2 + \sqrt{2} K + 1 \\
 * b_0 &= \frac{K^2}{D}, \qquad b_1 = 2 b_0, \qquad b_2 = b_0 \\
 * a_1 &= \frac{2(K^2 - 1)}{D}, \qquad a_2 = \frac{1 - \sqrt{2} K + K^2}{D}
 * \end{aligned}
 * \f]
 */
static void Calculate_Filter_Coefficient(float tau,
                                         float d_t,
                                         double b[3],
                                         double a[2])
{
    if (tau < 0.5f * d_t)
    {
        b[0] = 1.0;
        b[1] = 0.0;
        b[2] = 0.0;
        a[0] = 0.0;
        a[1] = 0.0;
        return;
    }

    const double cutoff_frequency =
        sqrt(2.0) / (2.0 * (double) PI * (double) tau);
    const double coefficient =
        tan((double) PI * cutoff_frequency * (double) d_t);
    const double denominator = coefficient * coefficient +
                               sqrt(2.0) * coefficient + 1.0;
    const double b0 = coefficient * coefficient / denominator;
    b[0] = b0;
    b[1] = 2.0 * b0;
    b[2] = b0;
    a[0] = 2.0 * (coefficient * coefficient - 1.0) / denominator;
    a[1] = (1.0 - sqrt(2.0) * coefficient +
            coefficient * coefficient) /
           denominator;
}

/**
 * @brief 复位向量滤波器状态
 */
static void Reset_Filter_State(uint32_t length,
                               double state[])
{
    const double invalid = (double) NAN;
    for (uint32_t i = 0U; i < 2U * length; i++)
    {
        state[i] = invalid;
    }
}

/**
 * @brief 对向量各分量执行VQF二阶低通
 * @details 启动阶段（累计采样时间 \f$k\Delta t < \tau\f$）输出算术滑动均值 \f$y_k = \frac{1}{k}\sum_{j=1}^{k} u_j\f$；
 * 达到 \f$k\Delta t \ge \tau\f$ 时以稳态初值 \f$s_0 = y_k(1 - b_0)\f$、\f$s_1 = y_k(b_2 - a_2)\f$
 * 初始化转置直接 II 型（DF-II Transposed）状态，此后按如下差分方程递推（\f$a[0]=a_1,\; a[1]=a_2\f$）：
 * \f[
 * \begin{aligned}
 * y_k &= b_0 u_k + s_{0,k-1} \\
 * s_{0,k} &= b_1 u_k - a_1 y_k + s_{1,k-1} \\
 * s_{1,k} &= b_2 u_k - a_2 y_k
 * \end{aligned}
 * \f]
 */
static void Filter_Vector(const float input[],
                          uint32_t length,
                          float tau,
                          float d_t,
                          const double b[3],
                          const double a[2],
                          double state[],
                          float output[])
{
    if (isnan(state[0]))
    {
        if (isnan(state[1]))
        {
            state[1] = 0.0;
            for (uint32_t i = 0U; i < length; i++)
            {
                state[2U + i] = 0.0;
            }
        }

        state[1] += 1.0;
        for (uint32_t i = 0U; i < length; i++)
        {
            state[2U + i] += (double) input[i];
            output[i] = (float) (state[2U + i] / state[1]);
        }

        if ((float) state[1] * d_t >= tau)
        {
            for (uint32_t i = 0U; i < length; i++)
            {
                state[2U * i] =
                    (double) output[i] * (1.0 - b[0]);
                state[2U * i + 1U] =
                    (double) output[i] * (b[2] - a[1]);
            }
        }
        return;
    }

    for (uint32_t i = 0U; i < length; i++)
    {
        const double input_value = (double) input[i];
        const double output_value = b[0] * input_value + state[2U * i];
        state[2U * i] = b[1] * input_value - a[0] * output_value +
                        state[2U * i + 1U];
        state[2U * i + 1U] = b[2] * input_value - a[1] * output_value;
        output[i] = (float) output_value;
    }
}

/**
 * @brief 计算三阶方阵的逆矩阵
 * @details 在双精度下通过伴随矩阵 \f$\mathrm{adj}(M)\f$ 与行列式 \f$\det(M)\f$ 求逆
 * （当 \f$\lvert \det(M) \rvert \le 10^{-12}\f$ 时判定奇异并返回 false）：
 * \f[
 * M^{-1} = \frac{1}{\det(M)}\mathrm{adj}(M)
 * \f]
 */
static bool Inverse_Matrix_3x3(
    Struct_Mat3_f32 input,
    Struct_Mat3_f32 *output)
{
    const double a = input.Data[0];
    const double b = input.Data[1];
    const double c = input.Data[2];
    const double d = input.Data[3];
    const double e = input.Data[4];
    const double f = input.Data[5];
    const double g = input.Data[6];
    const double h = input.Data[7];
    const double i = input.Data[8];

    const double cofactor_a = e * i - f * h;
    const double cofactor_b = c * h - b * i;
    const double cofactor_c = b * f - c * e;
    const double cofactor_d = f * g - d * i;
    const double cofactor_e = a * i - c * g;
    const double cofactor_f = c * d - a * f;
    const double cofactor_g = d * h - e * g;
    const double cofactor_h = b * g - a * h;
    const double cofactor_i = a * e - b * d;
    const double determinant =
        a * cofactor_a + b * cofactor_d + c * cofactor_g;

    if (fabs(determinant) <= 1.0e-12)
    {
        *output = (Struct_Mat3_f32){{0}};
        return (false);
    }

    const double inverse_determinant = 1.0 / determinant;
    output->Data[0] = (float) (cofactor_a * inverse_determinant);
    output->Data[1] = (float) (cofactor_b * inverse_determinant);
    output->Data[2] = (float) (cofactor_c * inverse_determinant);
    output->Data[3] = (float) (cofactor_d * inverse_determinant);
    output->Data[4] = (float) (cofactor_e * inverse_determinant);
    output->Data[5] = (float) (cofactor_f * inverse_determinant);
    output->Data[6] = (float) (cofactor_g * inverse_determinant);
    output->Data[7] = (float) (cofactor_h * inverse_determinant);
    output->Data[8] = (float) (cofactor_i * inverse_determinant);
    return (true);
}

bool Filter_VQF_Get_Initialized_Flag(const Struct_Filter_VQF *self)
{
    return (self->Initialized_Flag);
}

Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_3D(const Struct_Filter_VQF *self)
{
    return (self->Gyro_Quaternion);
}

Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_6D(const Struct_Filter_VQF *self)
{
    return (Normalize_Quaternion(Quaternion_Mul(self->Accel_Quaternion, self->Gyro_Quaternion)));
}

Struct_Vec3_f32 Filter_VQF_Get_Bias_Estimate(const Struct_Filter_VQF *self)
{
    return (self->Bias_Estimate);
}

bool Filter_VQF_Get_Rest_Detected(const Struct_Filter_VQF *self)
{
    return (self->Rest_Detected);
}

Struct_Vec2_f32 Filter_VQF_Get_Relative_Rest_Deviation(const Struct_Filter_VQF *self)
{
    Struct_Vec2_f32 result;
    const float gyro_threshold = self->Parameter.Rest_Threshold_Gyro_Deg_S * PI / 180.0f;
    result.Data[0] = gyro_threshold > 0.0f
                         ? sqrtf(self->Rest_Gyro_Squared_Deviation) / gyro_threshold
                         : 0.0f;
    result.Data[1] = self->Parameter.Rest_Threshold_Accel > 0.0f
                         ? sqrtf(self->Rest_Accel_Squared_Deviation) /
                               self->Parameter.Rest_Threshold_Accel
                         : 0.0f;
    return (result);
}

float Filter_VQF_Get_Last_Accel_Correction_Rate(const Struct_Filter_VQF *self)
{
    return (self->Last_Accel_Correction_Rate);
}

Struct_Vec3_f32 Filter_VQF_Get_Last_Corrected_Gyro(const Struct_Filter_VQF *self)
{
    return (self->Last_Corrected_Gyro);
}
