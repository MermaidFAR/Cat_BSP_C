/**
 * @file alg_filter_iir.c
 * @author zzm
 * @brief IIR滤波器
 * @version 1.1
 * @date 2026-07-31
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_iir.h"
#include "alg_basic.h"

#include <math.h>

/**
 * @brief 初始化一阶IIR低通滤波器
 * @details 按匹配极点法计算一阶平滑系数（截止频率限幅至 \f$f_c = \mathrm{clip}(f_{\mathrm{cut}}, 0, f_s / 2)\f$）：
 * \f[
 * \alpha = 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right) \in [0, 1]
 * \f]
 *
 * @param cutoff_frequency 截止频率, Hz
 * @param sampling_frequency 采样频率, Hz
 */
void Filter_IIR_First_Order_Init(Struct_Filter_IIR_First_Order *self, float cutoff_frequency,
                                 float sampling_frequency)
{
    self->Configured = true;
    if (Basic_Math_Is_Invalid_Float(cutoff_frequency) || Basic_Math_Is_Invalid_Float(sampling_frequency) ||
        cutoff_frequency <= 0.0f || sampling_frequency <= 0.0f)
    {
        // 参数无效时旁路滤波器, 避免产生NaN或冻结输出。
        self->Alpha = 1.0f;
    }
    else
    {
        const float clamped_cutoff_frequency =
            Basic_Math_Constrain_f32(cutoff_frequency, 0.0f, sampling_frequency / 2.0f);

        self->Alpha = 1.0f - expf(-2.0f * PI * clamped_cutoff_frequency / sampling_frequency);
        self->Alpha = Basic_Math_Constrain_f32(self->Alpha, 0.0f, 1.0f);
    }

    self->Now = 0.0f;
    self->Out = 0.0f;
    self->Initialized_Flag = false;
}

/**
 * @brief 执行一次一阶IIR低通滤波
 * @details 递推差分方程：
 * \f[
 * y[k] = y[k-1] + \alpha\bigl(x[k] - y[k-1]\bigr)
 * \f]
 */
void Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_IIR_First_Order *self)
{
    if (!self->Initialized_Flag)
    {
        return;
    }

    self->Out += self->Alpha * (self->Now - self->Out);
}

/**
 * @brief 初始化二阶IIR陷波滤波器
 * @details 当 \f$0 < f_0 < f_s / 2\f$ 且 \f$Q > 0\f$ 时，令 \f$\omega_0 = \frac{2\pi f_0}{f_s}\f$、
 * \f$\alpha = \frac{\sin\omega_0}{2Q}\f$、\f$a_0 = 1 + \alpha\f$：
 * \f[
 * b_0 = b_2 = \frac{1}{a_0}, \qquad b_1 = a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 *
 * @param center_frequency 陷波中心频率, Hz
 * @param sampling_frequency 采样频率, Hz
 * @param quality_factor 品质因数Q
 */
void Filter_IIR_Second_Order_Notch_Init(Struct_Filter_IIR_Second_Order_Notch *self, float center_frequency,
                                        float sampling_frequency, float quality_factor)
{
    self->Configured = true;
    self->B_0 = 1.0f;
    self->B_1 = 0.0f;
    self->B_2 = 0.0f;
    self->A_1 = 0.0f;
    self->A_2 = 0.0f;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(center_frequency) && !Basic_Math_Is_Invalid_Float(sampling_frequency) &&
        !Basic_Math_Is_Invalid_Float(quality_factor) && center_frequency > 0.0f &&
        sampling_frequency > 0.0f && center_frequency < sampling_frequency / 2.0f && quality_factor > 0.0f;

    if (parameter_valid)
    {
        const float angular_frequency = 2.0f * PI * center_frequency / sampling_frequency;
        const float cosine = cosf(angular_frequency);
        const float alpha = sinf(angular_frequency) / (2.0f * quality_factor);
        const float inverse_a_0 = 1.0f / (1.0f + alpha);

        self->B_0 = inverse_a_0;
        self->B_1 = -2.0f * cosine * inverse_a_0;
        self->B_2 = inverse_a_0;
        self->A_1 = self->B_1;
        self->A_2 = (1.0f - alpha) * inverse_a_0;
    }

    self->Now = 0.0f;
    self->Input_1 = 0.0f;
    self->Input_2 = 0.0f;
    self->Output_1 = 0.0f;
    self->Output_2 = 0.0f;
    self->Out = 0.0f;
    self->Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR陷波滤波
 * @details 直接 I 型差分方程：
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Filter_IIR_Second_Order_Notch_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Notch *self)
{
    if (!self->Initialized_Flag)
    {
        return;
    }

    const float output = self->B_0 * self->Now + self->B_1 * self->Input_1 + self->B_2 * self->Input_2 -
                         self->A_1 * self->Output_1 - self->A_2 * self->Output_2;

    if (Basic_Math_Is_Invalid_Float(output))
    {
        Filter_IIR_Second_Order_Notch_Reset(self, self->Now);
        return;
    }

    self->Input_2 = self->Input_1;
    self->Input_1 = self->Now;
    self->Output_2 = self->Output_1;
    self->Output_1 = output;
    self->Out = output;
}

/**
 * @brief 初始化二阶IIR低通滤波器
 * @details 当 \f$0 < f_c < f_s / 2\f$ 且 \f$Q > 0\f$ 时，令 \f$\omega_0 = \frac{2\pi f_c}{f_s}\f$、
 * \f$\alpha = \frac{\sin\omega_0}{2Q}\f$、\f$a_0 = 1 + \alpha\f$、
 * \f$1 - \cos\omega_0 = 2\sin^2(\omega_0 / 2)\f$：
 * \f[
 * \begin{aligned}
 * b_0 &= b_2 = \frac{\sin^2(\omega_0 / 2)}{a_0}, \qquad b_1 = \frac{2\sin^2(\omega_0 / 2)}{a_0} \\
 * a_1 &= \frac{-2\cos\omega_0}{a_0}, \qquad a_2 = \frac{1 - \alpha}{a_0}
 * \end{aligned}
 * \f]
 *
 * @param cutoff_frequency 截止频率, Hz
 * @param sampling_frequency 采样频率, Hz
 * @param quality_factor 品质因数Q
 */
void Filter_IIR_Second_Order_Low_Pass_Init(Struct_Filter_IIR_Second_Order_Low_Pass *self,
                                           float cutoff_frequency, float sampling_frequency,
                                           float quality_factor)
{
    self->Configured = true;
    self->B_0 = 1.0f;
    self->B_1 = 0.0f;
    self->B_2 = 0.0f;
    self->A_1 = 0.0f;
    self->A_2 = 0.0f;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(cutoff_frequency) && !Basic_Math_Is_Invalid_Float(sampling_frequency) &&
        !Basic_Math_Is_Invalid_Float(quality_factor) && cutoff_frequency > 0.0f &&
        sampling_frequency > 0.0f && cutoff_frequency < sampling_frequency / 2.0f && quality_factor > 0.0f;

    if (parameter_valid)
    {
        const float angular_frequency = 2.0f * PI * cutoff_frequency / sampling_frequency;
        const float cosine = cosf(angular_frequency);
        const float alpha = sinf(angular_frequency) / (2.0f * quality_factor);
        const float inverse_a_0 = 1.0f / (1.0f + alpha);
        const float half_sin = sinf(0.5f * angular_frequency);
        const float numerator = 2.0f * half_sin * half_sin;

        self->B_0 = 0.5f * numerator * inverse_a_0;
        self->B_1 = numerator * inverse_a_0;
        self->B_2 = self->B_0;
        self->A_1 = -2.0f * cosine * inverse_a_0;
        self->A_2 = (1.0f - alpha) * inverse_a_0;
    }

    self->Now = 0.0f;
    self->Input_1 = 0.0f;
    self->Input_2 = 0.0f;
    self->Output_1 = 0.0f;
    self->Output_2 = 0.0f;
    self->Out = 0.0f;
    self->Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR低通滤波
 * @details 直接 I 型差分方程：
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Filter_IIR_Second_Order_Low_Pass_TIM_Calculate_PeriodElapsedCallback(
    Struct_Filter_IIR_Second_Order_Low_Pass *self)
{
    if (!self->Initialized_Flag)
    {
        return;
    }

    const float output = self->B_0 * self->Now + self->B_1 * self->Input_1 + self->B_2 * self->Input_2 -
                         self->A_1 * self->Output_1 - self->A_2 * self->Output_2;

    if (Basic_Math_Is_Invalid_Float(output))
    {
        Filter_IIR_Second_Order_Low_Pass_Reset(self, self->Now);
        return;
    }

    self->Input_2 = self->Input_1;
    self->Input_1 = self->Now;
    self->Output_2 = self->Output_1;
    self->Output_1 = output;
    self->Out = output;
}

void Filter_IIR_First_Order_Default_Config(Struct_Filter_IIR_First_Order *self)
{
    *self = (Struct_Filter_IIR_First_Order){.Alpha = 1.0f, .Configured = true};
}

float Filter_IIR_First_Order_Get_Out(const Struct_Filter_IIR_First_Order *self)
{
    return self->Out;
}

float Filter_IIR_First_Order_Get_Alpha(const Struct_Filter_IIR_First_Order *self)
{
    return self->Configured ? self->Alpha : 1.0f;
}

bool Filter_IIR_First_Order_Get_Initialized_Flag(const Struct_Filter_IIR_First_Order *self)
{
    return self->Initialized_Flag;
}

void Filter_IIR_First_Order_Set_Now(Struct_Filter_IIR_First_Order *self, float now)
{
    if (!self->Configured)
    {
        Filter_IIR_First_Order_Default_Config(self);
    }
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }
    self->Now = now;

    // 首帧直接对齐输入, 避免滤波输出从0缓慢爬升造成启动冲击。
    if (!self->Initialized_Flag)
    {
        self->Out = self->Now;
        self->Initialized_Flag = true;
    }
}

void Filter_IIR_First_Order_Reset(Struct_Filter_IIR_First_Order *self, float value)
{
    if (!self->Configured)
    {
        Filter_IIR_First_Order_Default_Config(self);
    }
    self->Now = value;
    self->Out = value;
    self->Initialized_Flag = true;
}

void Filter_IIR_Second_Order_Notch_Default_Config(Struct_Filter_IIR_Second_Order_Notch *self)
{
    *self = (Struct_Filter_IIR_Second_Order_Notch){.B_0 = 1.0f, .Configured = true};
}

float Filter_IIR_Second_Order_Notch_Get_Out(const Struct_Filter_IIR_Second_Order_Notch *self)
{
    return self->Out;
}

bool Filter_IIR_Second_Order_Notch_Get_Initialized_Flag(const Struct_Filter_IIR_Second_Order_Notch *self)
{
    return self->Initialized_Flag;
}

void Filter_IIR_Second_Order_Notch_Set_Now(Struct_Filter_IIR_Second_Order_Notch *self, float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }

    self->Now = now;
    if (!self->Initialized_Flag)
    {
        Filter_IIR_Second_Order_Notch_Reset(self, self->Now);
    }
}

void Filter_IIR_Second_Order_Notch_Reset(Struct_Filter_IIR_Second_Order_Notch *self, float value)
{
    if (!self->Configured)
    {
        Filter_IIR_Second_Order_Notch_Default_Config(self);
    }
    self->Now = value;
    self->Input_1 = value;
    self->Input_2 = value;
    self->Output_1 = value;
    self->Output_2 = value;
    self->Out = value;
    self->Initialized_Flag = true;
}

void Filter_IIR_Second_Order_Low_Pass_Default_Config(Struct_Filter_IIR_Second_Order_Low_Pass *self)
{
    *self = (Struct_Filter_IIR_Second_Order_Low_Pass){.B_0 = 1.0f, .Configured = true};
}

float Filter_IIR_Second_Order_Low_Pass_Get_Out(const Struct_Filter_IIR_Second_Order_Low_Pass *self)
{
    return self->Out;
}

bool Filter_IIR_Second_Order_Low_Pass_Get_Initialized_Flag(
    const Struct_Filter_IIR_Second_Order_Low_Pass *self)
{
    return self->Initialized_Flag;
}

void Filter_IIR_Second_Order_Low_Pass_Set_Now(Struct_Filter_IIR_Second_Order_Low_Pass *self, float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }

    self->Now = now;
    if (!self->Initialized_Flag)
    {
        Filter_IIR_Second_Order_Low_Pass_Reset(self, self->Now);
    }
}

void Filter_IIR_Second_Order_Low_Pass_Reset(Struct_Filter_IIR_Second_Order_Low_Pass *self, float value)
{
    if (!self->Configured)
    {
        Filter_IIR_Second_Order_Low_Pass_Default_Config(self);
    }
    self->Now = value;
    self->Input_1 = value;
    self->Input_2 = value;
    self->Output_1 = value;
    self->Output_2 = value;
    self->Out = value;
    self->Initialized_Flag = true;
}
