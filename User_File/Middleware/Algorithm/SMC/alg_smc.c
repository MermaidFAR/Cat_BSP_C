/**
 * @file alg_smc.c
 * @author zzm
 * @brief 线性滑模面与饱和边界层滑模控制
 */

#include "alg_smc.h"

float SMC_Get_Out(const Struct_SMC *self)
{
    return (self->Out);
}

float SMC_Get_Surface(const Struct_SMC *self)
{
    return (self->Surface);
}

float SMC_Get_Lambda(const Struct_SMC *self)
{
    return (self->Lambda);
}

float SMC_Get_K(const Struct_SMC *self)
{
    return (self->K);
}

float SMC_Get_Eta(const Struct_SMC *self)
{
    return (self->Eta);
}

float SMC_Get_Boundary(const Struct_SMC *self)
{
    return (self->Boundary);
}

float SMC_Get_Gain(const Struct_SMC *self)
{
    return (self->Gain);
}

float SMC_Get_Out_Max(const Struct_SMC *self)
{
    return (self->Out_Max);
}

void SMC_Set_Lambda(Struct_SMC *self, float surface_coefficient)
{
    self->Lambda = surface_coefficient;
}

void SMC_Set_K(Struct_SMC *self, float k)
{
    self->K = k;
}

void SMC_Set_Eta(Struct_SMC *self, float eta)
{
    self->Eta = eta;
}

void SMC_Set_Boundary(Struct_SMC *self, float boundary)
{
    self->Boundary = boundary;
}

void SMC_Set_Gain(Struct_SMC *self, float gain)
{
    self->Gain = gain;
    self->Gain_Inverse = 1.0f / gain;
}

void SMC_Set_Out_Max(Struct_SMC *self, float out_max)
{
    self->Out_Max = out_max;
}

void SMC_Set_Target(Struct_SMC *self, float target, float target_dot, float target_ddot)
{
    self->Target = target;
    self->Target_Dot = target_dot;
    self->Target_DDot = target_ddot;
}

void SMC_Set_Now(Struct_SMC *self, float now, float now_dot)
{
    self->Now = now;
    self->Now_Dot = now_dot;
}

void SMC_Set_Model(Struct_SMC *self, float model)
{
    self->Model = model;
}

/**
 * @brief 初始化滑模控制器, 成功后清零输入与输出
 * @param surface_coefficient 滑模面系数, 1/s, 大于0
 * @param k 线性趋近增益, 1/s, 不小于0; 取0时为等速趋近律
 * @param eta 切换趋近增益, 与测量二阶导数同单位, 大于0
 * @param boundary 边界层半宽, 与测量一阶导数同单位, 大于0
 * @param gain 名义输入增益, 单位为测量二阶导数/控制输入, 非零, 允许为负
 * @param out_max 输出绝对值上限, 不小于0, 0为不限制
 * @return 参数有效时返回true, 否则保留原配置和输入输出并返回false
 * @note 理想模型且未饱和时, Eta大于匹配扰动上界可保证边界层外趋近。
 * 边界层内允许存在稳态误差; 离散部署时需按采样周期校验闭环稳定性。
 */
bool SMC_Init(Struct_SMC *self, float surface_coefficient, float k, float eta, float boundary, float gain, float out_max)
{
    if (Basic_Math_Is_Invalid_Float(surface_coefficient) ||
        Basic_Math_Is_Invalid_Float(k) ||
        Basic_Math_Is_Invalid_Float(eta) ||
        Basic_Math_Is_Invalid_Float(boundary) ||
        Basic_Math_Is_Invalid_Float(gain) ||
        Basic_Math_Is_Invalid_Float(out_max) ||
        surface_coefficient <= 0.0f || k < 0.0f || eta <= 0.0f ||
        boundary <= 0.0f || gain == 0.0f || out_max < 0.0f)
    {
        return (false);
    }

    float gain_inverse = 1.0f / gain;
    if (Basic_Math_Is_Invalid_Float(gain_inverse))
    {
        return (false);
    }

    self->Lambda = surface_coefficient;
    self->K = k;
    self->Eta = eta;
    self->Boundary = boundary;
    self->Gain = gain;
    self->Gain_Inverse = gain_inverse;
    self->Out_Max = out_max;

    self->Target = 0.0f;
    self->Target_Dot = 0.0f;
    self->Target_DDot = 0.0f;
    self->Now = 0.0f;
    self->Now_Dot = 0.0f;
    self->Model = 0.0f;
    self->Surface = 0.0f;
    self->Out = 0.0f;
    return (true);
}

/**
 * @brief 使用当前状态计算一次控制输出
 * @details u = (目标二阶导数 - Model + Lambda*de/dt + K*s + Eta*sat(s/Boundary)) / Gain。
 * \f[
 * \begin{aligned}
 * e &= r - y, \qquad \dot{e} = \dot{r} - \dot{y}, \qquad s = \dot{e} + \lambda e \\
 * u_{\mathrm{raw}} &= b^{-1}\!\left(\ddot{r} - f_{\mathrm{model}} + \lambda \dot{e} + k s + \eta \operatorname{clip}\!\left(\frac{s}{\phi}, -1, 1\right)\right) \\
 * u &=
 * \begin{cases}
 * \operatorname{clip}(u_{\mathrm{raw}}, -u_{\max}, u_{\max}), & u_{\max} > 0 \\
 * u_{\mathrm{raw}}, & u_{\max} = 0
 * \end{cases}
 * \end{aligned}
 * \f]
 * @note 调用前更新目标、测量及模型项; 本函数无时间历史, 由调用方周期调度。
 */
void SMC_TIM_Calculate_PeriodElapsedCallback(Struct_SMC *self)
{
    float error = self->Target - self->Now;
    float error_dot = self->Target_Dot - self->Now_Dot;
    self->Surface = error_dot + self->Lambda * error;
    float switching = Basic_Math_Constrain_f32(self->Surface / self->Boundary, -1.0f, 1.0f);

    const float reaching = (self->K == 0.0f) ? 0.0f : (self->K * self->Surface);
    self->Out = (self->Target_DDot - self->Model + self->Lambda * error_dot + reaching + self->Eta * switching) * self->Gain_Inverse;
    if (self->Out_Max > 0.0f)
    {
        self->Out = Basic_Math_Constrain_f32(self->Out, -self->Out_Max, self->Out_Max);
    }
}
