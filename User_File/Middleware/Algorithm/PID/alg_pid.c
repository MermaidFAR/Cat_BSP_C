/**
 * @file alg_pid.c
 * @author yssickjgd 1345578933@qq.com
 * @brief PID算法
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#include "alg_pid.h"

float PID_Get_Integral_Error(const Struct_PID *self)
{
    return (self->Integral_Error);
}

float PID_Get_Out(const Struct_PID *self)
{
    return (self->Out);
}

void PID_Set_K_P(Struct_PID *self, float k_p)
{
    self->K_P = k_p;
}

void PID_Set_K_I(Struct_PID *self, float k_i)
{
    self->K_I = k_i;
}

void PID_Set_K_D(Struct_PID *self, float k_d)
{
    self->K_D = k_d;
}

void PID_Set_K_F(Struct_PID *self, float k_f)
{
    self->K_F = k_f;
}

void PID_Set_I_Out_Max(Struct_PID *self, float i_out_max)
{
    self->I_Out_Max = i_out_max;
}

void PID_Set_Out_Max(Struct_PID *self, float out_max)
{
    self->Out_Max = out_max;
}

void PID_Set_I_Variable_Speed_A(Struct_PID *self, float i_variable_speed_a)
{
    self->I_Variable_Speed_A = i_variable_speed_a;
}

void PID_Set_I_Variable_Speed_B(Struct_PID *self, float i_variable_speed_b)
{
    self->I_Variable_Speed_B = i_variable_speed_b;
}

void PID_Set_I_Separate_Threshold(Struct_PID *self, float i_separate_threshold)
{
    self->I_Separate_Threshold = i_separate_threshold;
}

void PID_Set_Target(Struct_PID *self, float target)
{
    self->Target = target;
}

void PID_Set_Now(Struct_PID *self, float now)
{
    self->Now = now;
}

void PID_Set_Integral_Error(Struct_PID *self, float integral_error)
{
    self->Integral_Error = integral_error;
}

float PID_Get_K_P(const Struct_PID *self)
{
    return self->K_P;
}

float PID_Get_K_I(const Struct_PID *self)
{
    return self->K_I;
}

float PID_Get_K_D(const Struct_PID *self)
{
    return self->K_D;
}

float PID_Get_K_F(const Struct_PID *self)
{
    return self->K_F;
}

float PID_Get_I_Out_Max(const Struct_PID *self)
{
    return self->I_Out_Max;
}

float PID_Get_Out_Max(const Struct_PID *self)
{
    return self->Out_Max;
}

float PID_Get_I_Variable_Speed_A(const Struct_PID *self)
{
    return self->I_Variable_Speed_A;
}

float PID_Get_I_Variable_Speed_B(const Struct_PID *self)
{
    return self->I_Variable_Speed_B;
}

float PID_Get_I_Separate_Threshold(const Struct_PID *self)
{
    return self->I_Separate_Threshold;
}

float PID_Get_D_T(const Struct_PID *self)
{
    // C 的零初始化对象沿用旧构造器的 1 ms 采样周期。
    return self->D_T == 0.0f ? 0.001f : self->D_T;
}

Enum_PID_D_First PID_Get_D_First(const Struct_PID *self)
{
    return self->D_First;
}

float PID_Get_D_Filter_Cutoff(const Struct_PID *self)
{
    return self->D_Filter_Cutoff;
}

/**
 * @brief 更新参数并保留积分和差分历史。cfg 为 NULL 时载入默认参数。
 * @note 持续启用且 D_First 不变时保留滤波速率，首次启用或切换来源时从零开始。
 */
void PID_Init(Struct_PID *self, const PID_InitTypeDef *cfg)
{
    PID_InitTypeDef defaults;
    if (cfg == NULL)
    {
        PID_Default_Config(&defaults);
        cfg = &defaults;
    }
    if (Basic_Math_Is_Invalid_Float(cfg->D_T) || cfg->D_T <= 0.0f)
    {
        return;
    }
    const float d_filter_out = self->D_Filter_Cutoff > 0.0f && self->D_First == cfg->D_First
                                   ? Filter_IIR_First_Order_Get_Out(&self->D_Filter)
                                   : 0.0f;
    self->K_P = cfg->K_P;
    self->K_I = cfg->K_I;
    self->K_D = cfg->K_D;
    self->K_F = cfg->K_F;
    self->I_Out_Max = cfg->I_Out_Max;
    self->Out_Max = cfg->Out_Max;
    self->D_T = cfg->D_T;
    self->Dead_Zone = cfg->Dead_Zone;
    self->I_Variable_Speed_A = cfg->I_Variable_Speed_A;
    self->I_Variable_Speed_B = cfg->I_Variable_Speed_B;
    self->I_Separate_Threshold = cfg->I_Separate_Threshold;
    self->D_First = cfg->D_First;
    self->D_Filter_Cutoff = !Basic_Math_Is_Invalid_Float(cfg->D_Filter_Cutoff) && cfg->D_Filter_Cutoff > 0.0f
                                ? cfg->D_Filter_Cutoff
                                : 0.0f;
    if (self->D_Filter_Cutoff > 0.0f)
    {
        Filter_IIR_First_Order_Init(&self->D_Filter, self->D_Filter_Cutoff, 1.0f / self->D_T);
        // D 支路使用零初值/保留值，不采用 IIR 默认的首帧直通。
        Filter_IIR_First_Order_Reset(&self->D_Filter, d_filter_out);
    }
    else
    {
        Filter_IIR_First_Order_Reset(&self->D_Filter, 0.0f);
    }
}

float PID_Get_Target(const Struct_PID *self)
{
    return self->Target;
}

float PID_Get_Now(const Struct_PID *self)
{
    return self->Now;
}

float PID_Get_Error(const Struct_PID *self)
{
    return self->Pre_Error;
}

/**
 * @brief PID调整值, 计算周期与D_T相同
 *
 * @details 令 \f$ e_{\mathrm{raw},k} = r_k - y_k \f$，经连续死区得有效误差 \f$ e_k \f$ 与阈值幅值 \f$ a_k \f$：
 * \f[
 * e_k =
 * \begin{cases}
 * 0, & |e_{\mathrm{raw},k}| \le d_z \\
 * e_{\mathrm{raw},k} - \operatorname{sgn}(e_{\mathrm{raw},k})\, d_z, & |e_{\mathrm{raw},k}| > d_z
 * \end{cases}, \qquad
 * a_k =
 * \begin{cases}
 * 0, & |e_{\mathrm{raw},k}| \le d_z \\
 * |e_{\mathrm{raw},k}|, & |e_{\mathrm{raw},k}| > d_z
 * \end{cases}
 * \f]
 * 变速积分系数（\f$ A = B = 0 \f$ 时恒取 \f$ \gamma_k = 1 \f$）：
 * \f[
 * \gamma_k =
 * \begin{cases}
 * 1, & a_k \le A \\
 * \dfrac{B - a_k}{B - A}, & A < a_k < B \\
 * 0, & a_k \ge B
 * \end{cases}
 * \f]
 * 积分分离（\f$ K_I = 0 \f$ 或 \f$ \theta_{\mathrm{sep}} \neq 0 \land a_k \ge \theta_{\mathrm{sep}} \f$ 时 \f$ I_k = 0 \f$）与抗饱和（\f$ I_{\mathrm{out,max}} \neq 0 \f$ 时限幅）：
 * \f[
 * I_k = \operatorname{clip}\!\left(I_{k-1} + \gamma_k \Delta t\, e_k,\; -\left|\frac{I_{\mathrm{out,max}}}{K_I}\right|,\; \left|\frac{I_{\mathrm{out,max}}}{K_I}\right|\right), \qquad u_{I,k} = K_I I_k
 * \f]
 * 微分项（\f$ \Delta d_k = e_k - e_{k-1} \f$，微分先行时 \f$ \Delta d_k = y_{k-1} - y_k \f$）与总输出：
 * \f[
 * \begin{aligned}
 * u_{D,k} &=
 * \begin{cases}
 * K_D\,\mathcal{F}_{\mathrm{IIR}}\!\left(\dfrac{\Delta d_k}{\Delta t}\right), & f_{c,D} > 0 \\
 * \dfrac{K_D\,\Delta d_k}{\Delta t}, & f_{c,D} = 0
 * \end{cases} \\
 * u_k &= K_P e_k + u_{I,k} + u_{D,k} + K_F (r_k - r_{k-1})
 * \end{aligned}
 * \f]
 * 当 \f$ u_{\max} \neq 0 \f$ 时对总输出施加对称限幅 \f$ u_k \leftarrow \operatorname{clip}(u_k, -u_{\max}, u_{\max}) \f$。
 */
void PID_TIM_Calculate_PeriodElapsedCallback(Struct_PID *self)
{
    if (Basic_Math_Is_Invalid_Float(self->Target) || Basic_Math_Is_Invalid_Float(self->Now))
    {
        return;
    }

    const float d_t = PID_Get_D_T(self);
    float error = self->Target - self->Now;
    if (Basic_Math_Is_Invalid_Float(error))
    {
        return;
    }
    float abs_error = Basic_Math_Abs_f32(error);

    // 死区只处理局部误差，不改写调用者目标；正负边界均连续。
    if (abs_error <= self->Dead_Zone)
    {
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f)
    {
        error -= self->Dead_Zone;
    }
    else
    {
        error += self->Dead_Zone;
    }

    const float p_out = self->K_P * error;

    // 计算i项；为保留阈值调参语义，abs_error 在死区内为零、区外仍为原始误差幅值。
    float speed_ratio = 0.0f;
    if (self->I_Variable_Speed_A == 0.0f && self->I_Variable_Speed_B == 0.0f)
    {
        // 非变速积分
        speed_ratio = 1.0f;
    }
    else
    {
        // 变速积分
        if (abs_error <= self->I_Variable_Speed_A)
        {
            speed_ratio = 1.0f;
        }
        else if (self->I_Variable_Speed_A < abs_error && abs_error < self->I_Variable_Speed_B)
        {
            speed_ratio = (self->I_Variable_Speed_B - abs_error) / (self->I_Variable_Speed_B - self->I_Variable_Speed_A);
        }
        else if (abs_error >= self->I_Variable_Speed_B)
        {
            speed_ratio = 0.0f;
        }
    }
    // Ki 为零或进入分离区间时清空积分，避免重新启用时带入旧累积量。
    float next_integral = 0.0f;
    float i_out = 0.0f;
    const bool separate_integral = self->I_Separate_Threshold != 0.0f && abs_error >= self->I_Separate_Threshold;
    if (self->K_I != 0.0f && !separate_integral)
    {
        next_integral = self->Integral_Error + speed_ratio * d_t * error;
        if (!isfinite(next_integral))
        {
            return;
        }
        // 累加后限幅，保证本周期的积分输出也不越界；兼容负 Ki。
        if (self->I_Out_Max != 0.0f)
        {
            const float integral_max = Basic_Math_Abs_f32(self->I_Out_Max / self->K_I);
            Basic_Math_Constrain_Ptr_f32(&next_integral, -integral_max, integral_max);
        }
        i_out = self->K_I * next_integral;
    }

    // 计算d项

    const float d_delta = self->D_First == PID_D_FIRST_DISABLE
                              ? error - self->Pre_Error
                              : self->Pre_Now - self->Now;
    const bool filter_d = self->D_Filter_Cutoff > 0.0f;
    Struct_Filter_IIR_First_Order next_filter;
    float d_out;
    if (filter_d)
    {
        // 先滤波差分速率，再施加 self->K_D；self->K_D 为零时仍跟踪速率，但 D 输出为零。
        const float rate = d_delta / d_t;
        if (!isfinite(rate))
        {
            return;
        }
        next_filter = self->D_Filter;
        Filter_IIR_First_Order_Set_Now(&next_filter, rate);
        Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(&next_filter);
        d_out = self->K_D * Filter_IIR_First_Order_Get_Out(&next_filter);
    }
    else
    {
        // 关闭时保留原来的乘除顺序，不引入滤波延迟。
        d_out = self->K_D * d_delta / d_t;
    }

    const float f_out = self->K_F * (self->Target - self->Pre_Target);
    float next_out = p_out + i_out + d_out + f_out;
    if (!isfinite(error) || !isfinite(next_out))
    {
        return;
    }

    // 输出限幅
    if (self->Out_Max != 0.0f)
    {
        Basic_Math_Constrain_Ptr_f32(&next_out, -self->Out_Max, self->Out_Max);
    }

    // 所有候选值有效后再提交本周期状态。
    if (filter_d)
    {
        self->D_Filter = next_filter;
    }
    self->Integral_Error = next_integral;
    self->Out = next_out;
    self->Pre_Now = self->Now;
    self->Pre_Target = self->Target;
    self->Pre_Out = self->Out;
    self->Pre_Error = error;
}
void PID_Default_Config(PID_InitTypeDef *cfg)
{
    *cfg = (PID_InitTypeDef){.D_T = 0.001f};
}
