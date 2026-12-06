/**
 * @file alg_filter_iir.h
 * @author zzm
 * @brief IIR滤波器
 * @version 1.1
 * @date 2026-07-31
 */

#ifndef ALG_FILTER_IIR_H
#define ALG_FILTER_IIR_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 一阶IIR低通滤波器
 *
 * 使用匹配极点法计算系数:
 * y[k] = y[k-1] + alpha * (x[k] - y[k-1])
 * alpha = 1 - exp(-2 * PI * cutoff / sampling)
 */
typedef struct Struct_Filter_IIR_First_Order
{
    /* 初始化相关常量 --------------------------------------------------------*/

    float Alpha;

    /* 内部变量 --------------------------------------------------------------*/

    float Now;
    float Out;
    bool Initialized_Flag;
    bool Configured;
} Struct_Filter_IIR_First_Order;

void Filter_IIR_First_Order_Init(Struct_Filter_IIR_First_Order *self, float cutoff_frequency,
                                 float sampling_frequency);
float Filter_IIR_First_Order_Get_Out(const Struct_Filter_IIR_First_Order *self);
float Filter_IIR_First_Order_Get_Alpha(const Struct_Filter_IIR_First_Order *self);
bool Filter_IIR_First_Order_Get_Initialized_Flag(const Struct_Filter_IIR_First_Order *self);
void Filter_IIR_First_Order_Set_Now(Struct_Filter_IIR_First_Order *self, float now);
void Filter_IIR_First_Order_Reset(Struct_Filter_IIR_First_Order *self, float value);
void Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_IIR_First_Order *self);
void Filter_IIR_First_Order_Default_Config(Struct_Filter_IIR_First_Order *self);

/**
 * @brief Reusable, 二阶IIR陷波滤波器
 *
 * 使用归一化biquad直接I型结构:
 * y[k] = b0*x[k] + b1*x[k-1] + b2*x[k-2]
 *        - a1*y[k-1] - a2*y[k-2]
 */
typedef struct Struct_Filter_IIR_Second_Order_Notch
{
    /* 初始化相关常量 --------------------------------------------------------*/

    float B_0;
    float B_1;
    float B_2;
    float A_1;
    float A_2;

    /* 内部变量 --------------------------------------------------------------*/

    float Now;
    float Input_1;
    float Input_2;
    float Output_1;
    float Output_2;
    float Out;
    bool Initialized_Flag;
    bool Configured;
} Struct_Filter_IIR_Second_Order_Notch;

void Filter_IIR_Second_Order_Notch_Init(Struct_Filter_IIR_Second_Order_Notch *self, float center_frequency,
                                        float sampling_frequency, float quality_factor);
float Filter_IIR_Second_Order_Notch_Get_Out(const Struct_Filter_IIR_Second_Order_Notch *self);
bool Filter_IIR_Second_Order_Notch_Get_Initialized_Flag(const Struct_Filter_IIR_Second_Order_Notch *self);
void Filter_IIR_Second_Order_Notch_Set_Now(Struct_Filter_IIR_Second_Order_Notch *self, float now);
void Filter_IIR_Second_Order_Notch_Reset(Struct_Filter_IIR_Second_Order_Notch *self, float value);
void Filter_IIR_Second_Order_Notch_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Notch *self);
void Filter_IIR_Second_Order_Notch_Default_Config(Struct_Filter_IIR_Second_Order_Notch *self);

/**
 * @brief Reusable, 二阶IIR低通滤波器
 */
typedef struct Struct_Filter_IIR_Second_Order_Low_Pass
{
    float B_0;
    float B_1;
    float B_2;
    float A_1;
    float A_2;

    float Now;
    float Input_1;
    float Input_2;
    float Output_1;
    float Output_2;
    float Out;
    bool Initialized_Flag;
    bool Configured;
} Struct_Filter_IIR_Second_Order_Low_Pass;

void Filter_IIR_Second_Order_Low_Pass_Init(Struct_Filter_IIR_Second_Order_Low_Pass *self,
                                           float cutoff_frequency, float sampling_frequency,
                                           float quality_factor);
float Filter_IIR_Second_Order_Low_Pass_Get_Out(const Struct_Filter_IIR_Second_Order_Low_Pass *self);
bool Filter_IIR_Second_Order_Low_Pass_Get_Initialized_Flag(
    const Struct_Filter_IIR_Second_Order_Low_Pass *self);
void Filter_IIR_Second_Order_Low_Pass_Set_Now(Struct_Filter_IIR_Second_Order_Low_Pass *self, float now);
void Filter_IIR_Second_Order_Low_Pass_Reset(Struct_Filter_IIR_Second_Order_Low_Pass *self, float value);
void Filter_IIR_Second_Order_Low_Pass_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Low_Pass *self);
void Filter_IIR_Second_Order_Low_Pass_Default_Config(Struct_Filter_IIR_Second_Order_Low_Pass *self);

#ifdef __cplusplus
}
#endif

#endif
