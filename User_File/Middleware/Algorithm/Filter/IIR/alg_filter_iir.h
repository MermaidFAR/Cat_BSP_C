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
 * @details 使用匹配极点法计算系数（截止频率限幅至 \f$f_c = \mathrm{clip}(f_{\mathrm{cut}}, 0, f_s / 2)\f$）：
 * \f[
 * \begin{aligned}
 * \alpha &= 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right) \in [0, 1] \\
 * y[k] &= y[k-1] + \alpha\bigl(x[k] - y[k-1]\bigr) = \alpha x[k] + (1 - \alpha) y[k-1]
 * \end{aligned}
 * \f]
 * 离散传递函数为：
 * \f[
 * H(z) = \frac{\alpha}{1 - (1 - \alpha) z^{-1}}
 * \f]
 * 首帧有效样本直接对齐输出 \f$y[0] = x[0]\f$；参数非法时退化为旁路 \f$\alpha = 1\f$。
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

/**
 * @brief 初始化一阶 IIR 低通滤波器，按匹配极点法计算 \f$\alpha = 1 - \exp(-2\pi f_c / f_s)\f$。
 */
void Filter_IIR_First_Order_Init(Struct_Filter_IIR_First_Order *self, float cutoff_frequency,
                                 float sampling_frequency);
float Filter_IIR_First_Order_Get_Out(const Struct_Filter_IIR_First_Order *self);
float Filter_IIR_First_Order_Get_Alpha(const Struct_Filter_IIR_First_Order *self);
bool Filter_IIR_First_Order_Get_Initialized_Flag(const Struct_Filter_IIR_First_Order *self);
void Filter_IIR_First_Order_Set_Now(Struct_Filter_IIR_First_Order *self, float now);
void Filter_IIR_First_Order_Reset(Struct_Filter_IIR_First_Order *self, float value);

/**
 * @brief 执行一次一阶低通差分更新：\f$y[k] = y[k-1] + \alpha(x[k] - y[k-1])\f$。
 */
void Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_IIR_First_Order *self);
void Filter_IIR_First_Order_Default_Config(Struct_Filter_IIR_First_Order *self);

/**
 * @brief Reusable, 二阶IIR陷波滤波器
 * @details 使用归一化biquad直接I型结构，离散传递函数与差分方程为：
 * \f[
 * H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}
 * \f]
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 * 当 \f$0 < f_0 < f_s / 2\f$ 且品质因数 \f$Q > 0\f$ 时，令 \f$\omega_0 = \frac{2\pi f_0}{f_s}\f$、
 * \f$\alpha = \frac{\sin\omega_0}{2Q}\f$、\f$a_0 = 1 + \alpha\f$，归一化系数为：
 * \f[
 * b_0 = b_2 = \frac{1}{a_0}, \qquad b_1 = a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 * 参数非法时退化为旁路（\f$b_0 = 1,\; b_1 = b_2 = a_1 = a_2 = 0\f$）。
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

/**
 * @brief 初始化二阶 IIR 陷波滤波器，计算归一化 RBJ biquad 系数 \f$(b_0, b_1, b_2, a_1, a_2)\f$。
 */
void Filter_IIR_Second_Order_Notch_Init(Struct_Filter_IIR_Second_Order_Notch *self, float center_frequency,
                                        float sampling_frequency, float quality_factor);
float Filter_IIR_Second_Order_Notch_Get_Out(const Struct_Filter_IIR_Second_Order_Notch *self);
bool Filter_IIR_Second_Order_Notch_Get_Initialized_Flag(const Struct_Filter_IIR_Second_Order_Notch *self);
void Filter_IIR_Second_Order_Notch_Set_Now(Struct_Filter_IIR_Second_Order_Notch *self, float now);
void Filter_IIR_Second_Order_Notch_Reset(Struct_Filter_IIR_Second_Order_Notch *self, float value);

/**
 * @brief 执行一次二阶陷波直接 I 型更新：\f$y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]\f$。
 */
void Filter_IIR_Second_Order_Notch_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Notch *self);
void Filter_IIR_Second_Order_Notch_Default_Config(Struct_Filter_IIR_Second_Order_Notch *self);

/**
 * @brief Reusable, 二阶IIR低通滤波器
 * @details 使用归一化biquad直接I型结构，离散传递函数与差分方程为：
 * \f[
 * H(z) = \frac{b_0 + b_1 z^{-1} + b_2 z^{-2}}{1 + a_1 z^{-1} + a_2 z^{-2}}
 * \f]
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 * 当 \f$0 < f_c < f_s / 2\f$ 且品质因数 \f$Q > 0\f$ 时，令 \f$\omega_0 = \frac{2\pi f_c}{f_s}\f$、
 * \f$\alpha = \frac{\sin\omega_0}{2Q}\f$、\f$a_0 = 1 + \alpha\f$，并采用半角恒等式
 * \f$1 - \cos\omega_0 = 2\sin^2(\omega_0 / 2)\f$ 计算归一化系数以抑制低频数值抵消：
 * \f[
 * \begin{aligned}
 * b_0 &= b_2 = \frac{\sin^2(\omega_0 / 2)}{a_0}, \qquad b_1 = \frac{2\sin^2(\omega_0 / 2)}{a_0} \\
 * a_1 &= \frac{-2\cos\omega_0}{a_0}, \qquad a_2 = \frac{1 - \alpha}{a_0}
 * \end{aligned}
 * \f]
 * 参数非法时退化为旁路（\f$b_0 = 1,\; b_1 = b_2 = a_1 = a_2 = 0\f$）。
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

/**
 * @brief 初始化二阶 IIR 低通滤波器，计算归一化 RBJ biquad 系数 \f$(b_0, b_1, b_2, a_1, a_2)\f$。
 */
void Filter_IIR_Second_Order_Low_Pass_Init(Struct_Filter_IIR_Second_Order_Low_Pass *self,
                                           float cutoff_frequency, float sampling_frequency,
                                           float quality_factor);
float Filter_IIR_Second_Order_Low_Pass_Get_Out(const Struct_Filter_IIR_Second_Order_Low_Pass *self);
bool Filter_IIR_Second_Order_Low_Pass_Get_Initialized_Flag(
    const Struct_Filter_IIR_Second_Order_Low_Pass *self);
void Filter_IIR_Second_Order_Low_Pass_Set_Now(Struct_Filter_IIR_Second_Order_Low_Pass *self, float now);
void Filter_IIR_Second_Order_Low_Pass_Reset(Struct_Filter_IIR_Second_Order_Low_Pass *self, float value);

/**
 * @brief 执行一次二阶低通直接 I 型更新：\f$y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]\f$。
 */
void Filter_IIR_Second_Order_Low_Pass_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Low_Pass *self);
void Filter_IIR_Second_Order_Low_Pass_Default_Config(Struct_Filter_IIR_Second_Order_Low_Pass *self);

#ifdef __cplusplus
}
#endif

#endif
