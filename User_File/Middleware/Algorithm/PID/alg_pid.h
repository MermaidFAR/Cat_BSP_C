/**
 * @file alg_pid.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief PID算法
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#ifndef ALG_PID_H
#define ALG_PID_H

#include "alg_basic.h"
#include "alg_filter_iir.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

typedef enum Enum_PID_D_First
{
    PID_D_FIRST_DISABLE = 0,
    PID_D_FIRST_ENABLE,
} Enum_PID_D_First;

/**
 * @brief PID初始化结构体
 *
 */
typedef struct
{
    float K_P;
    float K_I;
    float K_D;
    float K_F;
    float I_Out_Max;
    float Out_Max;
    float D_T;
    float Dead_Zone;
    float I_Variable_Speed_A;
    float I_Variable_Speed_B;
    float I_Separate_Threshold;
    Enum_PID_D_First D_First;
    float D_Filter_Cutoff; // D 支路一阶 IIR 截止频率，Hz；0 关闭。
} PID_InitTypeDef;

/**
 * @brief Reusable, PID算法
 * @note 先 Init 后计算；参数须为有限值，D_T > 0 且与实际计算周期一致。
 *       Dead_Zone、Out_Max 为非负值；Init 保留 PID 历史，D 滤波启停规则见 Init。
 *       死区仅归零有效误差；已有积分、微分和前馈分量仍按当前状态输出。
 * @details 离散控制律由连续死区、变速积分、积分分离与抗饱和、微分先行/滤波及目标差分前馈组成。
 * 令原始误差 \f$ e_{\mathrm{raw},k} = r_k - y_k \f$，连续死区有效误差 \f$ e_k \f$ 与阈值判据幅值 \f$ a_k \f$ 为：
 * \f[
 * e_k =
 * \begin{cases}
 * 0, & |e_{\mathrm{raw},k}| \le d_z \\
 * e_{\mathrm{raw},k} - d_z, & e_{\mathrm{raw},k} > d_z \\
 * e_{\mathrm{raw},k} + d_z, & e_{\mathrm{raw},k} < -d_z
 * \end{cases}, \qquad
 * a_k =
 * \begin{cases}
 * 0, & |e_{\mathrm{raw},k}| \le d_z \\
 * |e_{\mathrm{raw},k}|, & |e_{\mathrm{raw},k}| > d_z
 * \end{cases}
 * \f]
 * 合成输出（当 \f$ u_{\max} \neq 0 \f$ 时施加对称限幅）：
 * \f[
 * u_{\mathrm{raw},k} = K_P e_k + u_{I,k} + u_{D,k} + K_F (r_k - r_{k-1}), \qquad
 * u_k = \operatorname{clip}\!\left(u_{\mathrm{raw},k},\; -u_{\max},\; u_{\max}\right)
 * \f]
 */
typedef struct Struct_PID
{
    float D_T;
    float Dead_Zone;
    Enum_PID_D_First D_First;
    float D_Filter_Cutoff;
    float Pre_Now;
    float Pre_Target;
    float Pre_Out;
    float Pre_Error;
    Struct_Filter_IIR_First_Order D_Filter;
    float Out;
    float K_P;
    float K_I;
    float K_D;
    float K_F;
    float I_Out_Max;
    float Out_Max;
    float I_Variable_Speed_A;
    float I_Variable_Speed_B;
    float I_Separate_Threshold;
    float Target;
    float Now;
    float Integral_Error;
} Struct_PID;

float PID_Get_Integral_Error(const Struct_PID *self);
float PID_Get_Out(const Struct_PID *self);
void PID_Set_K_P(Struct_PID *self, float k_p);
void PID_Set_K_I(Struct_PID *self, float k_i);
void PID_Set_K_D(Struct_PID *self, float k_d);
void PID_Set_K_F(Struct_PID *self, float k_f);
void PID_Set_I_Out_Max(Struct_PID *self, float i_out_max);
void PID_Set_Out_Max(Struct_PID *self, float out_max);
void PID_Set_I_Variable_Speed_A(Struct_PID *self, float i_variable_speed_a);
void PID_Set_I_Variable_Speed_B(Struct_PID *self, float i_variable_speed_b);
void PID_Set_I_Separate_Threshold(Struct_PID *self, float i_separate_threshold);
void PID_Set_Target(Struct_PID *self, float target);
void PID_Set_Now(Struct_PID *self, float now);
void PID_Set_Integral_Error(Struct_PID *self, float integral_error);
float PID_Get_K_P(const Struct_PID *self);
float PID_Get_K_I(const Struct_PID *self);
float PID_Get_K_D(const Struct_PID *self);
float PID_Get_K_F(const Struct_PID *self);
float PID_Get_I_Out_Max(const Struct_PID *self);
float PID_Get_Out_Max(const Struct_PID *self);
float PID_Get_I_Variable_Speed_A(const Struct_PID *self);
float PID_Get_I_Variable_Speed_B(const Struct_PID *self);
float PID_Get_I_Separate_Threshold(const Struct_PID *self);
float PID_Get_D_T(const Struct_PID *self);
Enum_PID_D_First PID_Get_D_First(const Struct_PID *self);
float PID_Get_D_Filter_Cutoff(const Struct_PID *self);
/**
 * 首次使用前将实例初始化为 {0}。NULL 配置使用 1 ms 默认采样周期。
 * 再次配置保留目标、输出、积分及差分历史，无效周期保留原配置。
 */
void PID_Init(Struct_PID *self, const PID_InitTypeDef *cfg);
float PID_Get_Target(const Struct_PID *self);
float PID_Get_Now(const Struct_PID *self);
float PID_Get_Error(const Struct_PID *self);
/**
 * @brief 执行一步周期 PID 计算（比例、变速/分离限幅积分、可选滤波微分与目标差分前馈）。
 * @details 积分项在 \f$ K_I = 0 \f$ 或 \f$ \theta_{\mathrm{sep}} \neq 0 \land a_k \ge \theta_{\mathrm{sep}} \f$ 时清零；
 * 否则按 \f$ I_k = \operatorname{clip}(I_{k-1} + \gamma_k \Delta t\, e_k,\; -|I_{\mathrm{out,max}} / K_I|,\; |I_{\mathrm{out,max}} / K_I|) \f$ 更新，
 * 微分项差分取 \f$ e_k - e_{k-1} \f$（普通）或 \f$ y_{k-1} - y_k \f$（微分先行）。
 */
void PID_TIM_Calculate_PeriodElapsedCallback(Struct_PID *self);

void PID_Default_Config(PID_InitTypeDef *cfg);

#ifdef __cplusplus
}
#endif

#endif
