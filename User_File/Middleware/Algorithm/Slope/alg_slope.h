/**
 * @file alg_slope.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 斜坡函数, 用于速度规划等
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-06-03 1.1 规划引入优先级方式
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

#ifndef ALG_SLOPE_H
#define ALG_SLOPE_H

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
 * @brief 规划优先类型, 分为目标值优先和真实值优先
 * 目标值优先, 即硬规划
 * 真实值优先, 即当前真实值夹在当前规划值和目标值之间, 当前规划值转为当前真实值
 *
 */
typedef enum Enum_Slope_First
{
    SLOPE_FIRST_REAL = 0,
    SLOPE_FIRST_TARGET,
} Enum_Slope_First;

/**
 * @brief Reusable, 斜坡函数本体
 * @details 设上一周期规划值为 \f$ p_{k-1} \f$、当前真实值为 \f$ y_k \f$、目标值为 \f$ r_k \f$，
 * 单步增幅与降幅上限为 \f$ \Delta_{\mathrm{inc}} \ge 0 \f$ 与 \f$ \Delta_{\mathrm{dec}} \ge 0 \f$。
 *
 * 起步点选择（仅 `SLOPE_FIRST_REAL` 且 \f$ y_k \f$ 位于 \f$ p_{k-1} \f$ 与 \f$ r_k \f$ 之间时采用真实值）：
 * \f[
 * s_k =
 * \begin{cases}
 * y_k, & \mathrm{SLOPE\_FIRST\_REAL} \land \left(p_{k-1} \le y_k \le r_k \lor r_k \le y_k \le p_{k-1}\right) \\
 * p_{k-1}, & \text{otherwise}
 * \end{cases}
 * \f]
 * 按幅值减小（朝零方向）与幅值增大（背零方向）选择步长并推进规划值：
 * \f[
 * \Delta_k =
 * \begin{cases}
 * \Delta_{\mathrm{dec}}, & s_k (r_k - s_k) < 0 \\
 * \Delta_{\mathrm{inc}}, & \text{otherwise}
 * \end{cases}, \qquad
 * p_k = s_k + \operatorname{clip}\!\left(r_k - s_k,\; -\Delta_k,\; \Delta_k\right)
 * \f]
 */
typedef struct Struct_Slope
{
    float Out;

    // 规划优先类型
    Enum_Slope_First Slope_First;
    // 当前规划值
    float Now_Planning;
    // 当前真实值
    float Now_Real;

    // 绝对值增量, 一次计算周期改变值
    float Increase_Value;
    // 绝对值减量, 一次计算周期改变值
    float Decrease_Value;
    // 目标值
    float Target;
} Struct_Slope;

void Slope_Init(Struct_Slope *self, float increase_value, float decrease_value, Enum_Slope_First slope_first);
float Slope_Get_Out(const Struct_Slope *self);
void Slope_Set_Now_Real(Struct_Slope *self, float now_real);
void Slope_Set_Increase_Value(Struct_Slope *self, float increase_value);
void Slope_Set_Decrease_Value(Struct_Slope *self, float decrease_value);
void Slope_Set_Target(Struct_Slope *self, float target);
/**
 * @brief 按规划优先级与非对称步长限幅推进一周期斜坡输出 \f$ p_k \f$。
 */
void Slope_TIM_Calculate_PeriodElapsedCallback(Struct_Slope *self);

#ifdef __cplusplus
}
#endif

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
