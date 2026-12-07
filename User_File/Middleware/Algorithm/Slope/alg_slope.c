/**
 * @file alg_slope.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 斜坡函数, 用于速度规划等
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-06-03 1.1 规划引入优先级方式
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_slope.h"
#include "alg_basic.h"

/**
 * @brief 初始化
 *
 * @param increase_value 增长最大幅度
 * @param decrease_value 降低最大幅度
 * @param slope_first 规划优先类型, 分为目标值优先和真实值优先
 */
void Slope_Init(Struct_Slope *self, float increase_value, float decrease_value, Enum_Slope_First slope_first)
{
    self->Increase_Value =
        (Basic_Math_Is_Invalid_Float(increase_value) || increase_value < 0.0f) ? 0.0f : increase_value;
    self->Decrease_Value =
        (Basic_Math_Is_Invalid_Float(decrease_value) || decrease_value < 0.0f) ? 0.0f : decrease_value;
    self->Slope_First = slope_first;
}

/**
 * @brief 斜坡函数调整值, 计算周期取决于调用者
 * @details 确定起步点 \f$ s_k \f$ 后，令剩余量 \f$ e_k = r_k - s_k \f$，按运动方向是否使幅值减小选取步长 \f$ \Delta_k \f$ 并更新规划值：
 * \f[
 * \begin{aligned}
 * s_k &=
 * \begin{cases}
 * y_k, & \mathrm{SLOPE\_FIRST\_REAL} \land \left(p_{k-1} \le y_k \le r_k \lor r_k \le y_k \le p_{k-1}\right) \\
 * p_{k-1}, & \text{otherwise}
 * \end{cases} \\
 * \Delta_k &=
 * \begin{cases}
 * \Delta_{\mathrm{dec}}, & s_k e_k < 0 \\
 * \Delta_{\mathrm{inc}}, & s_k e_k \ge 0
 * \end{cases}, \qquad
 * p_k = s_k + \operatorname{clip}\!\left(e_k,\; -\Delta_k,\; \Delta_k\right)
 * \end{aligned}
 * \f]
 */
void Slope_TIM_Calculate_PeriodElapsedCallback(Struct_Slope *self)
{
    if (Basic_Math_Is_Invalid_Float(self->Target) || Basic_Math_Is_Invalid_Float(self->Now_Real))
    {
        return;
    }

    float start = self->Now_Planning;
    if (self->Slope_First == SLOPE_FIRST_REAL &&
        ((self->Target >= self->Now_Real && self->Now_Real >= start) ||
         (self->Target <= self->Now_Real && self->Now_Real <= start)))
    {
        start = self->Now_Real;
    }

    const float remaining = self->Target - start;
    float next_out = self->Target;
    if (remaining > 0.0f)
    {
        const float step = start < 0.0f ? self->Decrease_Value : self->Increase_Value;
        if (remaining > step)
        {
            next_out = start + step;
        }
    }
    else if (remaining < 0.0f)
    {
        const float step = start > 0.0f ? self->Decrease_Value : self->Increase_Value;
        if (-remaining > step)
        {
            next_out = start - step;
        }
    }

    if (isfinite(next_out))
    {
        self->Out = next_out;
        self->Now_Planning = next_out;
    }
}

float Slope_Get_Out(const Struct_Slope *self)
{
    return (self->Out);
}

void Slope_Set_Now_Real(Struct_Slope *self, float now_real)
{
    self->Now_Real = now_real;
}

void Slope_Set_Increase_Value(Struct_Slope *self, float increase_value)
{
    self->Increase_Value = increase_value;
}

void Slope_Set_Decrease_Value(Struct_Slope *self, float decrease_value)
{
    self->Decrease_Value = decrease_value;
}

void Slope_Set_Target(Struct_Slope *self, float target)
{
    self->Target = target;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
