/**
 * @file alg_lqr.h
 * @brief 定长全状态反馈，控制律为 u = K * (x_ref - x_now)。
 */

#ifndef ALG_LQR_H
#define ALG_LQR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @details x_ref 和 x_now 分量应使用相同量纲、顺序和坐标系，例如 rad、rad/s。
 * 行主序增益 K[i * State_Dim + j] 的量纲为第 i 路控制量除以第 j 个状态量，限幅与控制量同单位。
 * 在应用层对连续或离散模型线性化，选择 Q、R 离线求 K，并核对闭环极点与限幅。
 * 离散 K 要与实际控制周期匹配。腿长等增益调度由应用层计算后调用 Set_Gain，
 * 同时更新对应平衡状态。非零平衡输入应由应用层按实际执行器限幅处理。
 * Init 成功后使用。实例由单一调用上下文持有，Set_Now/Set_Ref 接收已校验的状态。
 * 反馈计算异常时返回 false，整组输出回退到限幅内最接近零的值。
 *
 * 设状态维度 \f$ n = \mathrm{State\_Dim} \f$、控制维度 \f$ m = \mathrm{Control\_Dim} \f$，
 * 全状态反馈与逐通道盒限幅控制律为：
 * \f[
 * \mathbf{u} = \operatorname{clip}\!\left(\mathbf{K}(\mathbf{x}_{\mathrm{ref}} - \mathbf{x}_{\mathrm{now}}),\; \mathbf{u}_{\min},\; \mathbf{u}_{\max}\right)
 * \f]
 * 其中 \f$ \mathbf{K} \in \mathbb{R}^{m \times n} \f$ 按行主序存储，异常时各通道回退为
 * \f$ u_i = \operatorname{clip}(0, u_{\min,i}, u_{\max,i}) \f$。
 * @see https://github.com/HKUAstar/Balance-Model-2026
 * @see https://github.com/JerryGong0911/RM2024_Reborn_LegWheel_Chassis
 */
typedef struct Struct_LQR
{
    float *K;
    float *X_Ref;
    float *X_Now;
    float *U_Min;
    float *U_Max;
    float *Out;
    size_t State_Dim;
    size_t Control_Dim;
} Struct_LQR;

#define ALG_LQR_DEFINE(name, state_dim, control_dim)                                                                       \
    static float name##_gain[sizeof(float[(control_dim)][(state_dim)]) / sizeof(float)];                                                                 \
    static float name##_ref[(state_dim) > 0 ? (state_dim) : -1], name##_state[(state_dim)];                                \
    static float name##_min[(control_dim) > 0 ? (control_dim) : -1], name##_max[(control_dim)], name##_out[(control_dim)]; \
    static Struct_LQR name = {name##_gain, name##_ref, name##_state, name##_min, name##_max, name##_out, (state_dim), (control_dim)}

bool LQR_Init(Struct_LQR *self, const float *gain, const float *lower, const float *upper);
bool LQR_Set_Gain(Struct_LQR *self, const float *gain);
void LQR_Set_Ref(Struct_LQR *self, const float *reference);
void LQR_Set_Now(Struct_LQR *self, const float *state);
/**
 * @brief 计算全状态反馈控制输出 \f$ u_i = \operatorname{clip}\!\left(\sum_{j=0}^{n-1} K_{ij}(x_{\mathrm{ref},j} - x_{\mathrm{now},j}),\; u_{\min,i},\; u_{\max,i}\right) \f$。
 */
bool LQR_TIM_Calculate_PeriodElapsedCallback(Struct_LQR *self);
const float *LQR_Get_Out(const Struct_LQR *self);

#ifdef __cplusplus
}
#endif

#endif
