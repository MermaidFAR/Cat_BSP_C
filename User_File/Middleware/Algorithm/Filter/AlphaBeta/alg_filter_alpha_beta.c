/**
 * @file alg_filter_alpha_beta.c
 * @brief 固定周期和变步长标量 Alpha-Beta 滤波器
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_alpha_beta.h"
#include "alg_basic.h"

static bool Filter_Alpha_Beta_Update_State(Struct_Filter_Alpha_Beta *self, float measurement, float d_t,
                                           float alpha, float velocity_gain);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief 按临界阻尼离散二重极点 \f$z = e^{-s}\f$（\f$s = \Delta t / \tau\f$）计算增益 \f$(\alpha, \beta)\f$。
 * @details 令极点距单位圆距离 \f$p = 1 - e^{-s}\f$，小步长时采用 4 阶泰勒展开避免相近数相减误差：
 * \f[
 * p = \begin{cases}
 * s - \dfrac{s^2}{2} + \dfrac{s^3}{6} - \dfrac{s^4}{24}, & s < 0.01 \\[6pt]
 * 1 - e^{-s}, & s \ge 0.01
 * \end{cases}
 * \f]
 * \f[
 * \alpha = p(2 - p), \qquad \beta = p^2
 * \f]
 */
static void Alpha_Beta_Calculate_Gains(float tau, float d_t, float *alpha, float *beta)
{
    const float step = d_t / tau;
    // 计算 1 - exp(-step)。小步长使用泰勒展开，避免相近数相减丢失增益。
    const float pole_distance = step < 0.01f
                                    ? step * (1.0f - step * (0.5f - step * (1.0f / 6.0f - step / 24.0f)))
                                    : 1.0f - expf(-step);
    *alpha = pole_distance * (2.0f - pole_distance);
    *beta = pole_distance * pole_distance;
}

/**
 * @brief 以临界阻尼时间常数配置滤波器，成功后清空状态。
 * @param tau 观测器时间常数，正有限值，单位 s。
 * @param d_t 固定采样周期，正有限值，单位 s。
 * @return 参数有效时为 true，失败时保留原配置和状态。
 */
bool Filter_Alpha_Beta_Init(Struct_Filter_Alpha_Beta *self, float tau, float d_t)
{
    if (Basic_Math_Is_Invalid_Float(tau) || Basic_Math_Is_Invalid_Float(d_t) || tau <= 0.0f || d_t <= 0.0f)
    {
        return (false);
    }

    self->Tau = tau;
    self->D_T = d_t;
    Alpha_Beta_Calculate_Gains(tau, d_t, &self->Alpha, &self->Beta);
    self->Velocity_Gain = self->Beta / self->D_T;
    Filter_Alpha_Beta_Reset(self);
    return (true);
}

/**
 * @brief 使用手动增益配置滤波器，成功后清空状态。
 * @param alpha 位置校正增益，范围 (0, 1]。
 * @param beta 速度校正增益，范围 [0, 2]。
 * @param d_t 固定采样周期，正有限值，单位 s。
 * @return 参数有效时为 true，失败时保留原配置和状态。
 */
bool Filter_Alpha_Beta_Init_Gain(Struct_Filter_Alpha_Beta *self, float alpha, float beta, float d_t)
{
    if (Basic_Math_Is_Invalid_Float(alpha) || Basic_Math_Is_Invalid_Float(beta) ||
        Basic_Math_Is_Invalid_Float(d_t) || alpha <= 0.0f || alpha > 1.0f || beta < 0.0f || beta > 2.0f ||
        d_t <= 0.0f)
    {
        return (false);
    }

    self->Tau = 0.0f;
    self->D_T = d_t;
    self->Alpha = alpha;
    self->Beta = beta;
    self->Velocity_Gain = beta / d_t;
    Filter_Alpha_Beta_Reset(self);
    return (true);
}

/** @brief 清空样本历史和估计，等待首个有效测量，保留配置。 */
void Filter_Alpha_Beta_Reset(Struct_Filter_Alpha_Beta *self)
{
    self->Now = NAN;
    self->Position = 0.0f;
    self->Velocity = 0.0f;
    self->Initialized_Flag = false;
}

/** @brief 硬复位到已知状态。初始化标志置位，下一帧执行常规预测与更新。 */
void Filter_Alpha_Beta_Reset_State(Struct_Filter_Alpha_Beta *self, float position, float velocity)
{
    if (!isfinite(position) || !isfinite(velocity))
    {
        return;
    }
    self->Now = NAN;
    self->Position = position;
    self->Velocity = velocity;
    self->Initialized_Flag = true;
}

void Filter_Alpha_Beta_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Alpha_Beta *self)
{
    if (self->D_T > 0.0f && isfinite(self->Now))
    {
        (void) Filter_Alpha_Beta_Update_State(self, self->Now, self->D_T, self->Alpha, self->Velocity_Gain);
    }
}

/**
 * @brief 以实际采样间隔更新，固定周期配置保持不变。
 * @return 已配置且接受该样本时为 true，失败时保留原估计。
 */
bool Filter_Alpha_Beta_Update(Struct_Filter_Alpha_Beta *self, float measurement, float d_t)
{
    if (self->D_T == 0.0f || !isfinite(measurement) || !isfinite(d_t) || d_t <= 0.0f)
    {
        return (false);
    }

    float alpha = self->Alpha;
    float beta = self->Beta;
    if (self->Tau > 0.0f)
    {
        Alpha_Beta_Calculate_Gains(self->Tau, d_t, &alpha, &beta);
    }
    return (Filter_Alpha_Beta_Update_State(self, measurement, d_t, alpha, beta / d_t));
}

/**
 * @brief 执行一步常速度预测与残差校正。
 * @details 首次有效样本置 \f$\hat{x}_0 = z_0,\; \hat{v}_0 = 0\f$；此后给定 \f$\Delta t\f$、\f$\alpha\f$ 与 \f$K_v\f$：
 * \f[
 * \begin{aligned}
 * \hat{x}_{k|k-1} &= \hat{x}_{k-1} + \hat{v}_{k-1} \Delta t \\
 * r_k &= z_k - \hat{x}_{k|k-1} \\
 * \hat{x}_k &= \hat{x}_{k|k-1} + \alpha r_k \\
 * \hat{v}_k &= \hat{v}_{k-1} + K_v r_k
 * \end{aligned}
 * \f]
 */
static bool Filter_Alpha_Beta_Update_State(Struct_Filter_Alpha_Beta *self, float measurement, float d_t,
                                           float alpha, float velocity_gain)
{
    if (!self->Initialized_Flag)
    {
        self->Position = measurement;
        self->Velocity = 0.0f;
        self->Initialized_Flag = true;
        return (true);
    }

    const float predicted = self->Position + self->Velocity * d_t;
    const float residual = measurement - predicted;
    const float position = predicted + alpha * residual;
    const float velocity = self->Velocity + velocity_gain * residual;
    if (!isfinite(position) || !isfinite(velocity))
    {
        return (false);
    }

    self->Position = position;
    self->Velocity = velocity;
    return (true);
}

/**
 * @brief 从最后估计时刻外推，非法步长或计算溢出时返回当前位置。
 * @details 对于 \f$\Delta t_{\mathrm{pred}} \ge 0\f$：
 * \f[
 * \hat{x}(t_k + \Delta t_{\mathrm{pred}}) = \hat{x}_k + \hat{v}_k \Delta t_{\mathrm{pred}}
 * \f]
 */
float Filter_Alpha_Beta_Predict_Position(const Struct_Filter_Alpha_Beta *self, float delta_t)
{
    if (!self->Initialized_Flag || !isfinite(delta_t) || delta_t < 0.0f)
    {
        return (self->Position);
    }

    const float predicted = self->Position + self->Velocity * delta_t;
    return (isfinite(predicted) ? predicted : self->Position);
}

void Filter_Alpha_Beta_Default_Config(Struct_Filter_Alpha_Beta_Config *config)
{
    *config = (Struct_Filter_Alpha_Beta_Config){
        .Tau = 0.0f,
        .D_T = 0.001f,
    };
}

void Filter_Alpha_Beta_Set_Now(Struct_Filter_Alpha_Beta *self, float now)
{
    self->Now = now;
}

float Filter_Alpha_Beta_Get_Out(const Struct_Filter_Alpha_Beta *self)
{
    return (self->Position);
}

float Filter_Alpha_Beta_Get_Position(const Struct_Filter_Alpha_Beta *self)
{
    return (self->Position);
}

float Filter_Alpha_Beta_Get_Velocity(const Struct_Filter_Alpha_Beta *self)
{
    return (self->Velocity);
}

bool Filter_Alpha_Beta_Get_Initialized_Flag(const Struct_Filter_Alpha_Beta *self)
{
    return (self->Initialized_Flag);
}
