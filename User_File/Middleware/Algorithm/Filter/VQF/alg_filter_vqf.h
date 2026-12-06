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
void Filter_VQF_Init(Struct_Filter_VQF *self, const Struct_VQF_Parameter *parameter,
                     float gyro_d_t,
                     float accel_d_t);

void Filter_VQF_Reset(Struct_Filter_VQF *self);

void Filter_VQF_Update_Gyro(Struct_Filter_VQF *self, Struct_Vec3_f32 gyro);

void Filter_VQF_Update_Accel(Struct_Filter_VQF *self, Struct_Vec3_f32 accel);

void Filter_VQF_Set_Bias_Estimate(Struct_Filter_VQF *self, Struct_Vec3_f32 bias,
                                  float sigma);

void Filter_VQF_Set_Bias_Estimation_Enable(Struct_Filter_VQF *self, bool motion_enable,
                                           bool rest_enable);

float Filter_VQF_Get_Bias_Sigma(const Struct_Filter_VQF *self);

bool Filter_VQF_Get_Initialized_Flag(const Struct_Filter_VQF *self);

Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_3D(const Struct_Filter_VQF *self);

Struct_Quaternion_f32 Filter_VQF_Get_Quaternion_6D(const Struct_Filter_VQF *self);

Struct_Vec3_f32 Filter_VQF_Get_Bias_Estimate(const Struct_Filter_VQF *self);

bool Filter_VQF_Get_Rest_Detected(const Struct_Filter_VQF *self);

Struct_Vec2_f32 Filter_VQF_Get_Relative_Rest_Deviation(const Struct_Filter_VQF *self);

float Filter_VQF_Get_Last_Accel_Correction_Rate(const Struct_Filter_VQF *self);

Struct_Vec3_f32 Filter_VQF_Get_Last_Corrected_Gyro(const Struct_Filter_VQF *self);

#ifdef __cplusplus
}
#endif

#endif
