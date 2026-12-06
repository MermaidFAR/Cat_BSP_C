/**
 * @file alg_dob.h
 * @author zzm
 * @brief 一阶名义模型的Q滤波扰动观测器
 */

#ifndef ALG_DOB_H
#define ALG_DOB_H

#include "alg_basic.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

typedef struct Struct_DOB_Config
{
    float Gain;
    float Time_Constant;
    float Filter_Frequency;
    float D_T;
} Struct_DOB_Config;

void DOB_Default_Config(Struct_DOB_Config *cfg);

/**
 * @brief Reusable, 一阶名义模型DOB
 * @details 模型为 Time_Constant * dy/dt + y = Gain * (u + d)。
 * 使用零阶保持离散模型和两个相同实极点的Q滤波器。
 * y为测量输出, u为实际控制输入, d为输入端等效扰动。
 * 输出为上一采样区间等效扰动的滤波估计, 与u同单位, 可包含模型误差。
 * Init成功后使用, 调用方保证固定采样周期, y[k]与上一周期实际输入u[k-1]对齐。
 */
typedef struct Struct_DOB_First_Order
{
    float Gain_Inverse;
    float Filter_Alpha;
    float Difference_Gain;
    float Now;
    float Input;
    float Pre_Now;
    float Filter_Out;
    float Out;
} Struct_DOB_First_Order;

float DOB_First_Order_Get_Out(const Struct_DOB_First_Order *self);
void DOB_First_Order_Set_Now(Struct_DOB_First_Order *self, float now);
void DOB_First_Order_Set_Input(Struct_DOB_First_Order *self, float input);
bool DOB_First_Order_Init(Struct_DOB_First_Order *self, float gain, float time_constant, float filter_frequency, float d_t);
void DOB_First_Order_Reset(Struct_DOB_First_Order *self, float now);
void DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_DOB_First_Order *self);

#ifdef __cplusplus
}
#endif

#endif
