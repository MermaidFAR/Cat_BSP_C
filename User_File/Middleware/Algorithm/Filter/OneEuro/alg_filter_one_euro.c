/**
 * @file alg_filter_one_euro.c
 * @author zzm
 * @brief One Euro自适应低通滤波器
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_one_euro.h"
#include "alg_basic.h"

/**
 * @brief 配置固定采样周期及滤波参数, 成功后清空历史, 首帧对齐输入
 * @details 预计算采样频率 \f$f_s = \frac{1}{\Delta t}\f$ 与导数低通平滑系数：
 * \f[
 * \alpha_d = \frac{1}{1 + \dfrac{f_s}{2\pi f_{c,d}}}
 * \f]
 * 并校核 \f$\alpha_{\min} = \bigl(1 + \frac{f_s}{2\pi f_{c,\min}}\bigr)^{-1} > 0\f$ 有效。
 * @param min_cutoff_frequency 最低截止频率, Hz, 大于0
 * @param beta 速度对截止频率的影响系数, 非负, 数值依赖输入单位
 * @param derivative_cutoff_frequency 速度估计的低通截止频率, Hz, 大于0
 * @param d_t 采样周期, s, 大于0
 * @return 参数及系数有效时返回true, 否则保留原配置和状态
 */
bool Filter_One_Euro_Init(Struct_Filter_One_Euro *self, float min_cutoff_frequency, float beta,
                          float derivative_cutoff_frequency, float d_t)
{
    if (Basic_Math_Is_Invalid_Float(min_cutoff_frequency) || Basic_Math_Is_Invalid_Float(beta) ||
        Basic_Math_Is_Invalid_Float(derivative_cutoff_frequency) || Basic_Math_Is_Invalid_Float(d_t) ||
        min_cutoff_frequency <= 0.0f || beta < 0.0f || derivative_cutoff_frequency <= 0.0f || d_t <= 0.0f)
    {
        return (false);
    }

    float sampling_frequency = 1.0f / d_t;
    float derivative_alpha = 1.0f / (1.0f + sampling_frequency / (2.0f * PI * derivative_cutoff_frequency));
    float min_alpha = 1.0f / (1.0f + sampling_frequency / (2.0f * PI * min_cutoff_frequency));
    if (Basic_Math_Is_Invalid_Float(sampling_frequency) || Basic_Math_Is_Invalid_Float(derivative_alpha) ||
        derivative_alpha <= 0.0f || Basic_Math_Is_Invalid_Float(min_alpha) || min_alpha <= 0.0f)
    {
        return (false);
    }

    self->Min_Cutoff_Frequency = min_cutoff_frequency;
    self->Beta = beta;
    self->Sampling_Frequency = sampling_frequency;
    self->Derivative_Alpha = derivative_alpha;
    self->Now = 0.0f;
    self->Derivative_Out = 0.0f;
    self->Out = 0.0f;
    self->Initialized_Flag = false;
    return (true);
}

/**
 * @brief 将输入和输出对齐到给定值, 清空速度估计, 保留配置
 */
void Filter_One_Euro_Reset(Struct_Filter_One_Euro *self, float value)
{
    if (self->Sampling_Frequency == 0.0f)
    {
        self->Sampling_Frequency = 1000.0f;
        self->Min_Cutoff_Frequency = 1.0f;
    }
    self->Now = value;
    self->Out = value;
    self->Derivative_Out = 0.0f;
    self->Initialized_Flag = true;
}

/**
 * @brief 执行一次 One Euro 2023 修正版自适应低通滤波。
 * @details 更新方程：
 * \f[
 * \begin{aligned}
 * \dot{x}_k &= (x_k - \hat{x}_{k-1}) f_s \\
 * \hat{\dot{x}}_k &= \hat{\dot{x}}_{k-1} + \alpha_d \bigl(\dot{x}_k - \hat{\dot{x}}_{k-1}\bigr) \\
 * f_{c,k} &= f_{c,\min} + \beta \lvert \hat{\dot{x}}_k \rvert \\
 * \alpha_k &= \frac{1}{1 + \dfrac{f_s}{2\pi f_{c,k}}} \\
 * \hat{x}_k &= \hat{x}_{k-1} + \alpha_k \bigl(x_k - \hat{x}_{k-1}\bigr)
 * \end{aligned}
 * \f]
 */
void Filter_One_Euro_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_One_Euro *self)
{
    if (!self->Initialized_Flag)
    {
        return;
    }

    float derivative = (self->Now - self->Out) * self->Sampling_Frequency;
    self->Derivative_Out += self->Derivative_Alpha * (derivative - self->Derivative_Out);
    float cutoff = self->Min_Cutoff_Frequency + self->Beta * fabsf(self->Derivative_Out);
    float alpha = 1.0f / (1.0f + self->Sampling_Frequency / (2.0f * PI * cutoff));
    self->Out += alpha * (self->Now - self->Out);
}

void Filter_One_Euro_Default_Config(Struct_Filter_One_Euro_Config *config)
{
    *config = (Struct_Filter_One_Euro_Config){
        .Min_Cutoff_Frequency = 1.0f,
        .Beta = 0.0f,
        .Derivative_Cutoff_Frequency = 1.0f,
        .D_T = 0.001f,
    };
}

float Filter_One_Euro_Get_Out(const Struct_Filter_One_Euro *self)
{
    return (self->Out);
}

bool Filter_One_Euro_Get_Initialized_Flag(const Struct_Filter_One_Euro *self)
{
    return (self->Initialized_Flag);
}

void Filter_One_Euro_Set_Now(Struct_Filter_One_Euro *self, float now)
{
    if (Basic_Math_Is_Invalid_Float(now))
    {
        return;
    }
    self->Now = now;
    if (!self->Initialized_Flag)
    {
        Filter_One_Euro_Reset(self, self->Now);
    }
}
