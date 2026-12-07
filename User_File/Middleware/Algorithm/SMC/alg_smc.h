/**
 * @file alg_smc.h
 * @author zzm
 * @brief 线性滑模面与饱和边界层滑模控制
 */

#ifndef ALG_SMC_H
#define ALG_SMC_H

#include "alg_basic.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief Reusable, 单轴二阶对象滑模控制器
 * @details 模型为 d2y/dt2 = Model + Gain * u + d, Gain为名义输入增益, d为匹配扰动。
 * 误差e = Target - Now, 滑模面s = de/dt + Lambda * e。
 * 名义趋近律为ds/dt = -K * s - Eta * sat(s / Boundary), 以边界层减轻抖振。
 *
 * 跟踪误差、线性滑模面与饱和边界层趋近律（\f$ \lambda > 0,\; k \ge 0,\; \eta > 0,\; \phi > 0,\; b \neq 0 \f$）：
 * \f[
 * \begin{aligned}
 * e &= r - y, \qquad \dot{e} = \dot{r} - \dot{y}, \qquad s = \dot{e} + \lambda e \\
 * \dot{s} &= -k s - \eta \operatorname{sat}\!\left(\frac{s}{\phi}\right), \qquad
 * \operatorname{sat}(z) = \operatorname{clip}(z, -1, 1)
 * \end{aligned}
 * \f]
 * 结合名义二阶模型 \f$ \ddot{y} = f_{\mathrm{model}} + b u + d \f$，控制律与可选输出限幅为：
 * \f[
 * u_{\mathrm{raw}} = \frac{1}{b}\left(\ddot{r} - f_{\mathrm{model}} + \lambda \dot{e} + k s + \eta \operatorname{sat}\!\left(\frac{s}{\phi}\right)\right), \qquad
 * u =
 * \begin{cases}
 * \operatorname{clip}(u_{\mathrm{raw}}, -u_{\max}, u_{\max}), & u_{\max} > 0 \\
 * u_{\mathrm{raw}}, & u_{\max} = 0
 * \end{cases}
 * \f]
 * @note Init成功后使用; 调用方提供同一时刻的有限输入, 不在内部差分或积分。
 * 角度需由调用方展开为连续量; 输出饱和及采样延迟会影响趋近条件。
 * 参数Setter不重复检查, 调用方保证满足Init约束, 在同一控制上下文的两次计算之间更新。
 */
typedef struct Struct_SMC
{
    float Lambda;
    float K;
    float Eta;
    float Boundary;
    float Gain;
    float Gain_Inverse;
    float Out_Max;
    float Target;
    float Target_Dot;
    float Target_DDot;
    float Now;
    float Now_Dot;
    float Model;
    float Surface;
    float Out;
} Struct_SMC;

float SMC_Get_Out(const Struct_SMC *self);
float SMC_Get_Surface(const Struct_SMC *self);
float SMC_Get_Lambda(const Struct_SMC *self);
float SMC_Get_K(const Struct_SMC *self);
float SMC_Get_Eta(const Struct_SMC *self);
float SMC_Get_Boundary(const Struct_SMC *self);
float SMC_Get_Gain(const Struct_SMC *self);
float SMC_Get_Out_Max(const Struct_SMC *self);
void SMC_Set_Lambda(Struct_SMC *self, float surface_coefficient);
void SMC_Set_K(Struct_SMC *self, float k);
void SMC_Set_Eta(Struct_SMC *self, float eta);
void SMC_Set_Boundary(Struct_SMC *self, float boundary);
void SMC_Set_Gain(Struct_SMC *self, float gain);
void SMC_Set_Out_Max(Struct_SMC *self, float out_max);
void SMC_Set_Target(Struct_SMC *self, float target, float target_dot, float target_ddot);
void SMC_Set_Now(Struct_SMC *self, float now, float now_dot);
void SMC_Set_Model(Struct_SMC *self, float model);
bool SMC_Init(Struct_SMC *self, float surface_coefficient, float k, float eta, float boundary, float gain, float out_max);
/**
 * @brief 按当前状态计算滑模面 \f$ s = \dot{e} + \lambda e \f$ 及控制输出 \f$ u \f$。
 */
void SMC_TIM_Calculate_PeriodElapsedCallback(Struct_SMC *self);

#ifdef __cplusplus
}
#endif

#endif
