/**
 * @file alg_filter_vqf.h
 * @author zzm
 * @brief VQF姿态滤波器
 * @version 1.0
 * @date 2026-08-12
 *
 * SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
 * SPDX-FileCopyrightText: 2026 zzm
 * SPDX-License-Identifier: MIT
 */

#ifndef ALG_FILTER_VQF_H
#define ALG_FILTER_VQF_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "alg_basic.h"
#include "alg_quaternion.h"

#ifdef __cplusplus
extern "C" {
#endif
typedef struct Struct_VQF_Parameter
{
    ///< 加速度重力方向修正的时间常数，单位s；越大越平滑、收敛越慢。
    float Tau_Accel;
    ///< 是否在运动状态下利用重力方向约束估计陀螺仪零偏。
    bool Motion_Bias_Estimation_Enable;
    ///< 是否在静止确认后利用低通角速度估计陀螺仪零偏。
    bool Rest_Bias_Estimation_Enable;
    ///< 启动时零偏估计的标准差，单位deg/s；越大允许初期调整越快。
    float Bias_Sigma_Init_Deg_S;
    ///< 零偏协方差的遗忘时间，单位s；越大则长期估计越稳定。
    float Bias_Forgetting_Time;
    ///< 零偏估计和观测残差的绝对限幅，单位deg/s。
    float Bias_Clip_Deg_S;
    ///< 运动状态下零偏观测的标准差，单位deg/s；越小权重越高。
    float Bias_Sigma_Motion_Deg_S;
    ///< 运动时重力轴方向的观测权重因子；越小越不信任该方向的估计。
    float Bias_Vertical_Forgetting_Factor;
    ///< 静止状态下零偏观测的标准差，单位deg/s；越小权重越高。
    float Bias_Sigma_Rest_Deg_S;
    ///< 连续满足门限后判定静止的最短时间，单位s。
    float Rest_Min_Time;
    ///< 静止检测陀螺仪与加速度计低通滤波的时间常数，单位s。
    float Rest_Filter_Tau;
    ///< 静止检测允许的陀螺仪高频残差，单位deg/s。
    float Rest_Threshold_Gyro_Deg_S;
    ///< 静止检测允许的加速度高频残差，单位m/s^2。
    float Rest_Threshold_Accel;
} Struct_VQF_Parameter;

/**
 * @brief Reusable, 6D VQF（Versatile Quaternion-based Filter）姿态与陀螺仪零偏滤波器
 * @details 将 6D 姿态解耦为纯陀螺仪积分四元数 \f$q_g\f$（3D）与加速度计倾角校正四元数 \f$q_a\f$，
 * 两者均采用 Hamilton 约定 \f$q = (q_w, q_x, q_y, q_z)\f$，合成 6D 姿态为：
 * \f[
 * q_{6\mathrm{D}} = \frac{q_a \otimes q_g}{\lVert q_a \otimes q_g \rVert}
 * \f]
 *
 * 1. 陀螺仪 3D 指数映射积分（扣除零偏估计 \f$\hat{\mathbf{b}}\f$，\f$\boldsymbol{\omega}_k = \boldsymbol{\omega}_{\mathrm{raw},k} - \hat{\mathbf{b}}_{k-1}\f$，\f$\theta_k = \lVert \boldsymbol{\omega}_k \rVert \Delta t_g\f$）：
 * \f[
 * \begin{aligned}
 * \Delta q_g &= \left(\cos\frac{\theta_k}{2},\; \frac{\sin(\theta_k / 2)}{\lVert \boldsymbol{\omega}_k \rVert}\boldsymbol{\omega}_k\right) \\
 * q_{g,k} &= \frac{q_{g,k-1} \otimes \Delta q_g}{\lVert q_{g,k-1} \otimes \Delta q_g \rVert}
 * \end{aligned}
 * \f]
 *
 * 2. 惯性系低通滤波与最短弧倾角校正（\f$\bar{\mathbf{a}}_{I,k} = \mathrm{LPF}_{\tau_a}(R(q_g)\mathbf{a}_k)\f$，\f$\hat{\mathbf{a}}_{E,k} = \frac{R(q_a)\bar{\mathbf{a}}_{I,k}}{\lVert R(q_a)\bar{\mathbf{a}}_{I,k} \rVert} = [a_{E,x}, a_{E,y}, a_{E,z}]^\top\f$）：
 * \f[
 * q_w = \sqrt{\mathrm{clip}\!\left(\frac{a_{E,z} + 1}{2},\, 0,\, 1\right)}, \qquad
 * \Delta q_a = \begin{cases}
 * \left(q_w,\; \dfrac{a_{E,y}}{2 q_w},\; -\dfrac{a_{E,x}}{2 q_w},\; 0\right), & q_w > 10^{-6} \\[8pt]
 * (0,\; 1,\; 0,\; 0), & q_w \le 10^{-6}
 * \end{cases}
 * \f]
 * \f[
 * q_{a,k} = \frac{\Delta q_a \otimes q_{a,k-1}}{\lVert \Delta q_a \otimes q_{a,k-1} \rVert}
 * \f]
 *
 * 3. 陀螺仪零偏 3 维卡尔曼估计（协方差 \f$P_b\f$ 以 \f$(0.01\,^\circ/\mathrm{s})^2\f$ 缩放存储）：
 * \f[
 * \begin{aligned}
 * (P_b)_{ii} &\leftarrow (P_b)_{ii} + \sigma_w^2 \quad (\text{if } (P_b)_{ii} < P_0) \\
 * K &= P_b H^\top (H P_b H^\top + R)^{-1} \\
 * \hat{\mathbf{b}} &\leftarrow \mathrm{clip}\bigl(\hat{\mathbf{b}} + K\,\mathrm{clip}(\mathbf{e}, -b_{\mathrm{clip}}, b_{\mathrm{clip}}),\; -b_{\mathrm{clip}},\; b_{\mathrm{clip}}\bigr) \\
 * P_b &\leftarrow P_b - K H P_b
 * \end{aligned}
 * \f]
 * 其中静止模式下 \f$H = I_3\f$、\f$\mathbf{e} = \bar{\boldsymbol{\omega}}_k - \hat{\mathbf{b}}\f$、\f$R = \mathrm{diag}(R_r, R_r, R_r)\f$；
 * 运动模式下 \f$H = \mathrm{LPF}_{\tau_a}(R(q_{6\mathrm{D}}))\f$、\f$R = \mathrm{diag}(R_m, R_m, R_v)\f$，
 * 残差由加速度计倾角校正角速度与低通重力系零偏构成。
 */
typedef struct Struct_Filter_VQF
{
    /* 初始化相关常量 --------------------------------------------------------*/

    Struct_VQF_Parameter Parameter;
    float Gyro_D_T;
    float Accel_D_T;

    double Accel_Low_Pass_B[3];
    double Accel_Low_Pass_A[2];
    double Rest_Gyro_Low_Pass_B[3];
    double Rest_Gyro_Low_Pass_A[2];
    double Rest_Accel_Low_Pass_B[3];
    double Rest_Accel_Low_Pass_A[2];

    float Bias_Covariance_Init;
    float Bias_Process_Noise;
    float Bias_Motion_Noise;
    float Bias_Vertical_Noise;
    float Bias_Rest_Noise;

    /* 内部变量 --------------------------------------------------------------*/

    bool Initialized_Flag;
    Struct_Quaternion_f32 Gyro_Quaternion;
    Struct_Quaternion_f32 Accel_Quaternion;

    Struct_Vec3_f32 Last_Accel_Low_Pass;
    double Accel_Low_Pass_State[6];
    float Last_Accel_Correction_Rate;

    Struct_Vec3_f32 Bias_Estimate;
    Struct_Mat3_f32 Bias_Covariance;
    double Motion_Rotation_Low_Pass_State[18];
    double Motion_Bias_Low_Pass_State[4];

    bool Rest_Detected;
    double Rest_Time;
    float Rest_Gyro_Squared_Deviation;
    float Rest_Accel_Squared_Deviation;
    Struct_Vec3_f32 Rest_Last_Gyro_Low_Pass;
    Struct_Vec3_f32 Rest_Last_Accel_Low_Pass;
    double Rest_Gyro_Low_Pass_State[6];
    double Rest_Accel_Low_Pass_State[6];

    Struct_Vec3_f32 Last_Corrected_Gyro;
} Struct_Filter_VQF;

void VQF_Parameter_Default(Struct_VQF_Parameter *param);

/* NULL 或全零参数采用上述默认值。先调用 VQF_Parameter_Default 可覆盖单个配置项。 */
/**
 * @brief 初始化 VQF 滤波器，离线设计二阶 Butterworth 低通系数与零偏卡尔曼噪声参数。
 */
void Filter_VQF_Init(Struct_Filter_VQF *self, const Struct_VQF_Parameter *parameter,
                     float gyro_d_t,
                     float accel_d_t);

void Filter_VQF_Reset(Struct_Filter_VQF *self);

/**
 * @brief 更新陀螺仪角速度 \f$\boldsymbol{\omega}_{\mathrm{raw},k}\f$（单位 rad/s），执行静止检测并更新 \f$q_g\f$。
 * @details 扣除零偏后按指数映射步进：
 * \f[
 * \boldsymbol{\omega}_k = \boldsymbol{\omega}_{\mathrm{raw},k} - \hat{\mathbf{b}}_{k-1}, \qquad
 * q_{g,k} = \frac{q_{g,k-1} \otimes \Delta q_g(\boldsymbol{\omega}_k \Delta t_g)}{\lVert q_{g,k-1} \otimes \Delta q_g(\boldsymbol{\omega}_k \Delta t_g) \rVert}
 * \f]
 */
void Filter_VQF_Update_Gyro(Struct_Filter_VQF *self, Struct_Vec3_f32 gyro);

/**
 * @brief 更新加速度计比力 \f$\mathbf{a}_k\f$（单位 \f$\mathrm{m/s^2}\f$），更新静止状态、倾角四元数 \f$q_a\f$ 与陀螺仪零偏 \f$\hat{\mathbf{b}}\f$。
 */
void Filter_VQF_Update_Accel(Struct_Filter_VQF *self, Struct_Vec3_f32 accel);

/**
 * @brief 手动设置陀螺仪零偏估计 \f$\hat{\mathbf{b}}\f$（限幅至 \f$\pm b_{\mathrm{clip}}\f$）及初始不确定度 \f$\sigma\f$（\f$P_b = \bigl(\frac{18000}{\pi}\sigma\bigr)^2 I_3\f$）。
 */
void Filter_VQF_Set_Bias_Estimate(Struct_Filter_VQF *self, Struct_Vec3_f32 bias,
                                  float sigma);

void Filter_VQF_Set_Bias_Estimation_Enable(Struct_Filter_VQF *self, bool motion_enable,
                                           bool rest_enable);

/**
 * @brief 获取陀螺仪零偏标准差上界（基于协方差矩阵无穷范数 \f$\lVert P_b \rVert_\infty = \max_i \sum_j \lvert (P_b)_{ij} \rvert\f$）：
 * \f[
 * \sigma_b = \frac{\pi}{18000}\sqrt{\mathrm{clip}\!\left(\lVert P_b \rVert_\infty,\, 0,\, P_0\right)}
 * \f]
 */
float Filter_VQF_Get_Bias_Sigma(const Struct_Filter_VQF *self);

bool Filter_VQF_Get_Initialized_Flag(const Struct_Filter_VQF *self);

/**
 * @brief 获取纯陀螺仪积分的 3D 姿态四元数 \f$q_g\f$。
 */
Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_3D(const Struct_Filter_VQF *self);

/**
 * @brief 获取融合加速度计倾角校正后的 6D 姿态四元数 \f$q_{6\mathrm{D}} = \frac{q_a \otimes q_g}{\lVert q_a \otimes q_g \rVert}\f$。
 */
Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_6D(const Struct_Filter_VQF *self);

Struct_Vec3_f32 Filter_VQF_Get_Bias_Estimate(const Struct_Filter_VQF *self);

bool Filter_VQF_Get_Rest_Detected(const Struct_Filter_VQF *self);

/**
 * @brief 获取相对静止门限的陀螺仪与加速度计归一化高频偏差：
 * \f[
 * \left(\frac{\lVert \boldsymbol{\omega}_k - \bar{\boldsymbol{\omega}}_k \rVert_2}{\theta_{\omega,\mathrm{th}}},\;
 * \frac{\lVert \mathbf{a}_k - \bar{\mathbf{a}}_k \rVert_2}{a_{\mathrm{th}}}\right)
 * \f]
 */
Struct_Vec2_f32 Filter_VQF_Get_Relative_Rest_Deviation(const Struct_Filter_VQF *self);

/**
 * @brief 获取最近一次加速度计倾角校正角速度 \f$\omega_{\mathrm{corr},k} = \frac{\arccos(\mathrm{clip}(a_{E,z}, -1, 1))}{\Delta t_a}\f$（单位 rad/s）。
 */
float Filter_VQF_Get_Last_Accel_Correction_Rate(const Struct_Filter_VQF *self);

Struct_Vec3_f32 Filter_VQF_Get_Last_Corrected_Gyro(const Struct_Filter_VQF *self);

#ifdef __cplusplus
}
#endif

#endif
