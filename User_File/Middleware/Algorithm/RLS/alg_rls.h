/**
 * @file alg_rls.h
 * @brief 定长递推最小二乘辨识
 */

#ifndef ALG_RLS_H
#define ALG_RLS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define RLS_MAX_DIMENSION 6

/**
 * @brief 对线性模型 y = φᵀθ 作定长递推最小二乘估计。
 * @details 观测模型为 \f$ y_k = \boldsymbol{\varphi}_k^\top \boldsymbol{\theta} \f$，
 * 初始协方差 \f$ \mathbf{P}_0 = P_0 \mathbf{I}_d \f$（\f$ P_0 > 0 \f$），遗忘因子 \f$ \lambda \in (0, 1] \f$。
 * 支持标准指数遗忘（RLS_Update）与单方向遗忘 SIFt-RLS（RLS_Update_Directional）。
 * @author zzm
 */
typedef struct Struct_RLS
{
    double Parameters[RLS_MAX_DIMENSION];
    double Initial_Parameters[RLS_MAX_DIMENSION];
    double Covariance[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION];
    double Initial_Covariance;
    double Forgetting_Factor;
    uint8_t Dimension;
    bool Initialized_Flag;
} Struct_RLS;

/**
 * @brief 配置遗忘因子和初始协方差 P = initial_covariance*I。
 * @param dimension 特征和参数个数，范围为 1 到 RLS_MAX_DIMENSION。
 * @param forgetting_factor 取值 (0, 1]，越小越重视近期样本。
 * @param initial_covariance 初始协方差的正对角值。
 * @param initial_parameters 初始参数数组，长度为 dimension。传 NULL 时从零开始。
 * @author zzm
 */
bool RLS_Init(Struct_RLS *self, uint8_t dimension, float forgetting_factor, float initial_covariance,
              const float *initial_parameters);
/**
 * @brief 用一组时间对齐的特征和测量更新参数与协方差。
 * @details 标准指数遗忘 RLS 递推（对称化秩一更新）：
 * \f[
 * \begin{aligned}
 * \mathbf{k}_k &= \frac{\mathbf{P}_{k-1}\boldsymbol{\varphi}_k}{\lambda + \boldsymbol{\varphi}_k^\top \mathbf{P}_{k-1}\boldsymbol{\varphi}_k} \\
 * \hat{\boldsymbol{\theta}}_k &= \hat{\boldsymbol{\theta}}_{k-1} + \mathbf{k}_k \left(y_k - \boldsymbol{\varphi}_k^\top \hat{\boldsymbol{\theta}}_{k-1}\right) \\
 * \mathbf{P}_k &= \frac{1}{\lambda}\left(\frac{\mathbf{P}_{k-1} + \mathbf{P}_{k-1}^\top}{2} - \mathbf{k}_k \boldsymbol{\varphi}_k^\top \mathbf{P}_{k-1}\right)
 * \end{aligned}
 * \f]
 * @param features 特征数组，长度为初始化时的 dimension。
 * @param measurement 对应的标量观测值。
 * @return true 已接纳该样本。false 时保留上次成功更新的状态。
 * @author zzm
 */
bool RLS_Update(Struct_RLS *self, const float *features, float measurement);
/**
 * @brief 标量观测的 SIFt-RLS 更新，仅在本帧特征提供信息的方向遗忘。
 * @details 当 \f$ \lambda < 1 \f$ 且 \f$ P_0 \|\boldsymbol{\varphi}_k\|_2^2 \ge 1 - \lambda \f$ 时，
 * 通过 Cholesky 分解 \f$ \mathbf{P}_{k-1} = \mathbf{L}\mathbf{L}^\top \f$ 与 \f$ \mathbf{L}\mathbf{z} = \boldsymbol{\varphi}_k \f$
 * 求得 \f$ \boldsymbol{\varphi}_k^\top \mathbf{P}_{k-1}^{-1}\boldsymbol{\varphi}_k = \|\mathbf{z}\|_2^2 \f$，先沿 \f$ \boldsymbol{\varphi}_k \f$ 方向放大先验协方差：
 * \f[
 * \mathbf{P}_{\mathrm{prior}} = \mathbf{P}_{k-1} + \frac{1 - \lambda}{\lambda\,\boldsymbol{\varphi}_k^\top \mathbf{P}_{k-1}^{-1}\boldsymbol{\varphi}_k}\,\boldsymbol{\varphi}_k \boldsymbol{\varphi}_k^\top
 * \f]
 * 否则取 \f$ \mathbf{P}_{\mathrm{prior}} = \mathbf{P}_{k-1} \f$；随后按 \f$ \lambda_{\mathrm{eff}} = 1 \f$ 执行测量更新。
 * @note P0 * ‖φ‖² 小于 1 - λ 时只执行测量更新，以免微弱输入持续放大方差。
 *       P0 为初始协方差标量。λ = 1 时与 Update 相同。
 * @see https://arxiv.org/abs/2404.10844
 */
bool RLS_Update_Directional(Struct_RLS *self, const float *features, float measurement);
void RLS_Default(Struct_RLS *self);
void RLS_Reset(Struct_RLS *self);
bool RLS_Get_Parameters(const Struct_RLS *self, float *out, uint8_t capacity);
float RLS_Get_Parameter(const Struct_RLS *self, uint8_t index);
uint8_t RLS_Get_Dimension(const Struct_RLS *self);
bool RLS_Get_Initialized_Flag(const Struct_RLS *self);

#ifdef __cplusplus
}
#endif

#endif
