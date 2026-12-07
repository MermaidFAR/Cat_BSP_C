/**
 * @file alg_rls.c
 * @brief 定长递推最小二乘辨识
 */

#include "alg_rls.h"

#include <float.h>
#include <math.h>

/**
 * @brief 对称正定协方差矩阵的下三角 Cholesky 分解 \f$ \mathbf{P} = \mathbf{L}\mathbf{L}^\top \f$。
 */
static bool RLS_Cholesky(double matrix[][RLS_MAX_DIMENSION],
                         double lower[][RLS_MAX_DIMENSION], uint8_t dimension)
{
    for (uint8_t i = 0; i < dimension; i++)
    {
        for (uint8_t j = 0; j <= i; j++)
        {
            double value = matrix[j][i];
            for (uint8_t k = 0; k < j; k++)
            {
                value -= lower[i][k] * lower[j][k];
            }
            if (i == j)
            {
                if (!(value > 0.0) || !isfinite(value))
                {
                    return false;
                }
                lower[i][j] = sqrt(value);
            }
            else
            {
                lower[i][j] = value / lower[j][j];
            }
        }
    }
    return true;
}

static bool RLS_Update_Sample(Struct_RLS *self, const float *features, float measurement, bool directional);

bool RLS_Init(Struct_RLS *self, uint8_t dimension, float forgetting_factor, float initial_covariance,
              const float *initial_parameters)
{
    if (dimension == 0 || dimension > RLS_MAX_DIMENSION ||
        !isfinite(forgetting_factor) || forgetting_factor <= 0.0f || forgetting_factor > 1.0f ||
        !isfinite(initial_covariance) || initial_covariance <= 0.0f)
    {
        return (false);
    }

    for (uint8_t i = 0; i < dimension; i++)
    {
        if (initial_parameters != NULL && !isfinite(initial_parameters[i]))
        {
            return (false);
        }
    }

    self->Dimension = dimension;
    self->Forgetting_Factor = forgetting_factor;
    self->Initial_Covariance = initial_covariance;
    for (uint8_t i = 0; i < RLS_MAX_DIMENSION; i++)
    {
        self->Initial_Parameters[i] = i < dimension && initial_parameters != NULL ? initial_parameters[i] : 0.0f;
    }
    self->Initialized_Flag = true;
    RLS_Reset(self);
    return (true);
}

bool RLS_Update(Struct_RLS *self, const float *features, float measurement)
{
    return RLS_Update_Sample(self, features, measurement, false);
}

bool RLS_Update_Directional(Struct_RLS *self, const float *features, float measurement)
{
    return RLS_Update_Sample(self, features, measurement, true);
}

/**
 * @brief 统一执行标准 RLS 或方向遗忘 SIFt-RLS 单样本更新。
 * @details 方向遗忘模式在 \f$ \lambda < 1 \land P_0 \|\boldsymbol{\varphi}_k\|_2^2 \ge 1 - \lambda \f$ 时构造先验协方差
 * \f[
 * \mathbf{P}_{\mathrm{prior}} = \mathbf{P}_{k-1} + \frac{1 - \lambda}{\lambda\,\|\mathbf{L}^{-1}\boldsymbol{\varphi}_k\|_2^2}\,\boldsymbol{\varphi}_k \boldsymbol{\varphi}_k^\top, \qquad \lambda_{\mathrm{eff}} = 1
 * \f]
 * 标准模式取 \f$ \mathbf{P}_{\mathrm{prior}} = \mathbf{P}_{k-1},\; \lambda_{\mathrm{eff}} = \lambda \f$。随后执行测量校正与对称化协方差更新：
 * \f[
 * \begin{aligned}
 * \mathbf{k}_k &= \frac{\mathbf{P}_{\mathrm{prior}}\boldsymbol{\varphi}_k}{\lambda_{\mathrm{eff}} + \boldsymbol{\varphi}_k^\top \mathbf{P}_{\mathrm{prior}}\boldsymbol{\varphi}_k} \\
 * \hat{\boldsymbol{\theta}}_k &= \hat{\boldsymbol{\theta}}_{k-1} + \mathbf{k}_k \left(y_k - \boldsymbol{\varphi}_k^\top \hat{\boldsymbol{\theta}}_{k-1}\right) \\
 * \mathbf{P}_k &= \frac{1}{\lambda_{\mathrm{eff}}}\left(\frac{\mathbf{P}_{\mathrm{prior}} + \mathbf{P}_{\mathrm{prior}}^\top}{2} - \mathbf{k}_k \boldsymbol{\varphi}_k^\top \mathbf{P}_{\mathrm{prior}}\right)
 * \end{aligned}
 * \f]
 * 提交前校验 \f$ P_{ii} > 0 \f$ 且所有 \f$ 2 \times 2 \f$ 主子式满足 \f$ \dfrac{P_{ij}^2}{P_{ii} P_{jj}} < 1 \f$。
 */
static bool RLS_Update_Sample(Struct_RLS *self, const float *features, float measurement, bool directional)
{
    if (!self->Initialized_Flag || features == NULL || !isfinite(measurement))
    {
        return (false);
    }

    double feature_norm_squared = 0.0;
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        if (!isfinite(features[i]))
        {
            return false;
        }
        feature_norm_squared += (double) features[i] * (double) features[i];
    }

    double covariance_feature[RLS_MAX_DIMENSION] = {0};
    double new_parameters[RLS_MAX_DIMENSION];
    double new_covariance[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION];
    double (*prior)[RLS_MAX_DIMENSION] = self->Covariance;
    // φᵀφ 是该观测沿自身方向增加的精度，(1-λ)/P0 是初始精度的一次遗忘量。
    if (directional && self->Forgetting_Factor < 1.0 &&
        self->Initial_Covariance * feature_norm_squared >= 1.0 - self->Forgetting_Factor)
    {
        double lower[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION];
        if (!RLS_Cholesky(self->Covariance, lower, self->Dimension))
        {
            return false;
        }
        // 解 L z = φ，得到 φᵀ P⁻¹ φ = zᵀz。观测只有一行，无需求逆或 SVD。
        double whitened[RLS_MAX_DIMENSION];
        double information = 0.0;
        for (uint8_t i = 0; i < self->Dimension; i++)
        {
            double value = features[i];
            for (uint8_t j = 0; j < i; j++)
            {
                value -= lower[i][j] * whitened[j];
            }
            whitened[i] = value / lower[i][i];
            information += whitened[i] * whitened[i];
        }
        if (!(information > 0.0) || !isfinite(information))
        {
            return false;
        }
        // SIFt-RLS 式 (28)：测量前只沿 φ 增加协方差。
        const double direction_scale = ((1.0 - self->Forgetting_Factor) / self->Forgetting_Factor) / information;
        for (uint8_t i = 0; i < self->Dimension; i++)
        {
            for (uint8_t j = i; j < self->Dimension; j++)
            {
                const double value = self->Covariance[i][j] + direction_scale * (double) features[i] * (double) features[j];
                new_covariance[i][j] = value;
                new_covariance[j][i] = value;
            }
        }
        prior = new_covariance;
    }

    double prediction = 0.0;
    const double uniform_forgetting = directional ? 1.0 : self->Forgetting_Factor;
    double quad = 0.0;
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        prediction += (double) features[i] * self->Parameters[i];
        for (uint8_t j = 0; j < self->Dimension; j++)
        {
            covariance_feature[i] += prior[i][j] * (double) features[j];
        }
        quad += (double) features[i] * covariance_feature[i];
    }
    const double denominator = uniform_forgetting + quad;
    // 防止 λ 在 λ + φᵀPφ 中被浮点舍入吞没，避免秩一减法退化为奇异矩阵。
    if (!isfinite(quad) || quad < 0.0 || !isfinite(denominator) || !(denominator > quad))
    {
        return false;
    }

    const double correction = ((double) measurement - prediction) / denominator;
    const double inverse_forgetting = 1.0 / uniform_forgetting;
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        new_parameters[i] = self->Parameters[i] + covariance_feature[i] * correction;
        const double gain = covariance_feature[i] / denominator;
        for (uint8_t j = i; j < self->Dimension; j++)
        {
            // 取更新矩阵及其转置的平均，只计算一次对称的秩一修正。
            const double symmetric = 0.5 * prior[i][j] + 0.5 * prior[j][i];
            const double value = (symmetric - gain * covariance_feature[j]) * inverse_forgetting;
            new_covariance[i][j] = value;
            new_covariance[j][i] = value;
        }
    }

    // 轻量核对候选协方差有限、对角为正、主子式严格正定及参数可由 float 返回，省去每步 Cholesky 验算。
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        if (!isfinite(new_covariance[i][i]) || !(new_covariance[i][i] > 0.0) ||
            !(fabs(new_parameters[i]) <= (double) FLT_MAX))
        {
            return false;
        }
    }
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        for (uint8_t j = i + 1; j < self->Dimension; j++)
        {
            const double off = new_covariance[i][j];
            const double r_ij = off / new_covariance[i][i];
            const double r_ji = off / new_covariance[j][j];
            if (!isfinite(off) || !(r_ij * r_ji < 1.0))
            {
                return false;
            }
        }
    }

    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        self->Parameters[i] = new_parameters[i];
        for (uint8_t j = 0; j < self->Dimension; j++)
        {
            self->Covariance[i][j] = new_covariance[i][j];
        }
    }
    return (true);
}

void RLS_Reset(Struct_RLS *self)
{
    if (!self->Initialized_Flag)
    {
        return;
    }

    for (uint8_t i = 0; i < RLS_MAX_DIMENSION; i++)
    {
        self->Parameters[i] = self->Initial_Parameters[i];
        for (uint8_t j = 0; j < RLS_MAX_DIMENSION; j++)
        {
            self->Covariance[i][j] = i == j && i < self->Dimension ? self->Initial_Covariance : 0.0;
        }
    }
}

bool RLS_Get_Parameters(const Struct_RLS *self, float *out, uint8_t capacity)
{
    if (!self->Initialized_Flag || out == NULL || capacity < self->Dimension)
    {
        return (false);
    }
    for (uint8_t i = 0; i < self->Dimension; i++)
    {
        out[i] = (float) self->Parameters[i];
    }
    return (true);
}

float RLS_Get_Parameter(const Struct_RLS *self, uint8_t index)
{
    if (!self->Initialized_Flag || index >= self->Dimension)
    {
        return (0.0f);
    }
    return ((float) self->Parameters[index]);
}

uint8_t RLS_Get_Dimension(const Struct_RLS *self)
{
    return (self->Dimension);
}

bool RLS_Get_Initialized_Flag(const Struct_RLS *self)
{
    return (self->Initialized_Flag);
}

void RLS_Default(Struct_RLS *self)
{
    *self = (Struct_RLS){.Forgetting_Factor = 1.0};
}
