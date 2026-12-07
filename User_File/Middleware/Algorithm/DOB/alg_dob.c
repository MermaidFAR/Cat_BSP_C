/**
 * @file alg_dob.c
 * @author zzm
 * @brief 一阶名义模型的Q滤波扰动观测器
 */

#include "alg_dob.h"

#include <math.h>

float DOB_First_Order_Get_Out(const Struct_DOB_First_Order *self)
{
    return (self->Out);
}

void DOB_First_Order_Set_Now(Struct_DOB_First_Order *self, float now)
{
    self->Now = now;
}

void DOB_First_Order_Set_Input(Struct_DOB_First_Order *self, float input)
{
    self->Input = input;
}

/**
 * @brief 初始化DOB, 成功后按零初值复位
 * @param gain 名义模型静态增益, 非零
 * @param time_constant 名义模型时间常数, s, 大于0
 * @param filter_frequency Q滤波器的双重极点频率, Hz, 大于0且小于采样频率的一半
 * @param d_t 固定采样周期, s, 大于0
 * @return 参数及系数有效时返回true, 否则保留原配置和状态并返回false
 * @note 极点频率不是整个Q的-3dB截止频率; 非零初始测量需另行Reset对齐。
 * @details 离散系数计算公式：
 * \f[
 * \beta = 1 - e^{-\Delta t / \tau}, \qquad
 * \alpha = 1 - e^{-2\pi f_c \Delta t}, \qquad
 * g_{\Delta} = \frac{\alpha}{K \beta}
 * \f]
 */
bool DOB_First_Order_Init(Struct_DOB_First_Order *self, float gain, float time_constant, float filter_frequency, float d_t)
{
    if (Basic_Math_Is_Invalid_Float(gain) ||
        Basic_Math_Is_Invalid_Float(time_constant) ||
        Basic_Math_Is_Invalid_Float(filter_frequency) ||
        Basic_Math_Is_Invalid_Float(d_t) ||
        gain == 0.0f || time_constant <= 0.0f ||
        filter_frequency <= 0.0f || d_t <= 0.0f ||
        filter_frequency * d_t >= 0.5f)
    {
        return (false);
    }

    // beta = 1-exp(-Ts/tau), 名义离散模型为y[k]=(1-beta)*y[k-1]+Gain*beta*(u+d)[k-1]
    // expm1f避免指数接近1时, 直接相减损失精度
    float model_step = -expm1f(-d_t / time_constant);
    float gain_inverse = 1.0f / gain;
    float filter_alpha = -expm1f(-2.0f * PI * filter_frequency * d_t);
    // 将逆模型的1/(Gain*beta)与第一级Q的alpha合并
    float difference_gain = filter_alpha / (gain * model_step);
    if (Basic_Math_Is_Invalid_Float(gain_inverse) ||
        Basic_Math_Is_Invalid_Float(difference_gain) || filter_alpha <= 0.0f)
    {
        return (false);
    }

    self->Gain_Inverse = gain_inverse;
    self->Filter_Alpha = filter_alpha;
    self->Difference_Gain = difference_gain;

    DOB_First_Order_Reset(self, 0.0f);
    return (true);
}

/**
 * @brief 以当前测量值为起点清空观测状态
 * @param now 复位时刻的测量y[0], 与后续Set_Now同单位
 * @details 下一次计算应传入一个采样周期后的测量值及该周期实际施加的输入。
 * 保留模型和滤波系数, 将扰动估计及两级滤波状态清零。
 */
void DOB_First_Order_Reset(Struct_DOB_First_Order *self, float now)
{
    self->Now = now;
    self->Pre_Now = now;
    self->Input = 0.0f;
    self->Filter_Out = 0.0f;
    self->Out = 0.0f;
}

/**
 * @brief 按配置采样周期执行一次扰动观测
 * @details 逆模型残差为(y[k]-(1-beta)*y[k-1])/(Gain*beta)-u[k-1]。
 * 第一级将残差与低通合并计算, 再串联第二级低通, 不先生成未滤波的差分商。
 * \f[
 * \begin{aligned}
 * \tilde{d}_{k-1} &= \frac{y_k - (1 - \beta) y_{k-1}}{K \beta} - u_{k-1} = \frac{y_k - y_{k-1}}{K \beta} + K^{-1} y_{k-1} - u_{k-1} \\
 * q_{1,k} &= q_{1,k-1} + g_{\Delta}(y_k - y_{k-1}) + \alpha\left(K^{-1} y_{k-1} - u_{k-1} - q_{1,k-1}\right) \\
 * \hat{d}_k &= \hat{d}_{k-1} + \alpha\left(q_{1,k} - \hat{d}_{k-1}\right)
 * \end{aligned}
 * \f]
 * @note 每次调用前更新Now和Input; 一个采样周期计算一次。
 */
void DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_DOB_First_Order *self)
{
    if (Basic_Math_Is_Invalid_Float(self->Now) || Basic_Math_Is_Invalid_Float(self->Input))
    {
        return;
    }

    const float next_filter_out = self->Filter_Out +
                                  self->Difference_Gain * (self->Now - self->Pre_Now) +
                                  self->Filter_Alpha * (self->Gain_Inverse * self->Pre_Now - self->Input - self->Filter_Out);
    const float next_out = self->Out + self->Filter_Alpha * (next_filter_out - self->Out);
    if (Basic_Math_Is_Invalid_Float(next_filter_out) || Basic_Math_Is_Invalid_Float(next_out))
    {
        return;
    }

    self->Filter_Out = next_filter_out;
    self->Out = next_out;
    self->Pre_Now = self->Now;
}

void DOB_Default_Config(Struct_DOB_Config *cfg)
{
    *cfg = (Struct_DOB_Config){.D_T = 0.001f};
}
