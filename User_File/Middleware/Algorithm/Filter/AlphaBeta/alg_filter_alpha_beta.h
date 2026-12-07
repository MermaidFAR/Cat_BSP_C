/**
 * @file alg_filter_alpha_beta.h
 * @brief 固定周期和变步长标量 Alpha-Beta 滤波器
 */

#ifndef ALG_FILTER_ALPHA_BETA_H
#define ALG_FILTER_ALPHA_BETA_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 基于常速度模型估计位置和速度。
 * @details 位置和测量值同单位 U，速度为 U/s，时间常数和步长为 s。
 * 时间常数越小响应越快，越大越平滑。对于周期采样，每次 Set_Now 后计算一次。
 * 对于异步采样，Update 接收距上次接受的测量值经过的时间。同一实例由单一上下文调用。
 * Init 或 Reset 后，首个有效测量直接确定位置，速度置零。
 * Reset_State 则直接设置有效状态，后续测量从该位置和速度继续预测。
 *
 * 状态预测与量测更新方程（步长 \f$\Delta t > 0\f$，测量值 \f$z_k\f$）：
 * \f[
 * \begin{aligned}
 * \hat{x}_{k|k-1} &= \hat{x}_{k-1} + \hat{v}_{k-1} \Delta t \\
 * r_k &= z_k - \hat{x}_{k|k-1} \\
 * \hat{x}_k &= \hat{x}_{k|k-1} + \alpha r_k \\
 * \hat{v}_k &= \hat{v}_{k-1} + \frac{\beta}{\Delta t} r_k
 * \end{aligned}
 * \f]
 * 首个有效样本初始化为 \f$\hat{x}_0 = z_0,\; \hat{v}_0 = 0\f$。
 *
 * 当按临界阻尼时间常数 \f$\tau > 0\f$ 配置时，令 \f$s = \Delta t / \tau\f$、\f$p = 1 - e^{-s}\f$，增益为：
 * \f[
 * \begin{aligned}
 * \alpha &= p(2 - p) = 1 - e^{-2s} \\
 * \beta &= p^2 = (1 - e^{-s})^2
 * \end{aligned}
 * \f]
 */
typedef struct Struct_Filter_Alpha_Beta
{
    float Tau; // 零表示手动增益模式。
    float D_T; // 零表示尚未配置。
    float Alpha;
    float Beta;
    float Velocity_Gain; // 固定周期的 Beta / D_T。

    float Now; // 等待 Set_Now 提供周期测量。
    float Position;
    float Velocity;
    bool Initialized_Flag;
} Struct_Filter_Alpha_Beta;

/**
 * @brief 以临界阻尼时间常数 \f$\tau\f$ 和固定周期 \f$\Delta t\f$ 初始化滤波器。
 * @details 按 \f$s = \Delta t / \tau\f$、\f$p = 1 - e^{-s}\f$ 计算临界阻尼增益：
 * \f[
 * \alpha = p(2 - p), \qquad \beta = p^2, \qquad K_v = \frac{\beta}{\Delta t}
 * \f]
 */
bool Filter_Alpha_Beta_Init(Struct_Filter_Alpha_Beta *self, float tau, float d_t);

/**
 * @brief 以手动增益 \f$\alpha \in (0, 1]\f$、\f$\beta \in [0, 2]\f$ 和固定周期 \f$\Delta t > 0\f$ 初始化滤波器，
 *        并预计算速度校正增益 \f$K_v = \beta / \Delta t\f$。
 */
bool Filter_Alpha_Beta_Init_Gain(Struct_Filter_Alpha_Beta *self, float alpha, float beta, float d_t);
void Filter_Alpha_Beta_Reset(Struct_Filter_Alpha_Beta *self);
void Filter_Alpha_Beta_Reset_State(Struct_Filter_Alpha_Beta *self, float position, float velocity);
void Filter_Alpha_Beta_Set_Now(Struct_Filter_Alpha_Beta *self, float now);

/**
 * @brief 固定周期 \f$\Delta t\f$ 步进更新，使用预计算的 \f$\alpha\f$ 与 \f$K_v = \beta / \Delta t\f$：
 * \f[
 * \begin{aligned}
 * \hat{x}_{k|k-1} &= \hat{x}_{k-1} + \hat{v}_{k-1} \Delta t, \qquad r_k = z_k - \hat{x}_{k|k-1} \\
 * \hat{x}_k &= \hat{x}_{k|k-1} + \alpha r_k, \qquad \hat{v}_k = \hat{v}_{k-1} + K_v r_k
 * \end{aligned}
 * \f]
 */
void Filter_Alpha_Beta_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Alpha_Beta *self);

/**
 * @brief 变步长 \f$\Delta t\f$ 更新；时间常数模式下按当前 \f$\Delta t / \tau\f$ 实时重算 \f$(\alpha, \beta)\f$，
 *        手动模式下复用固定 \f$(\alpha, \beta)\f$ 并以 \f$K_v = \beta / \Delta t\f$ 更新速度。
 */
bool Filter_Alpha_Beta_Update(Struct_Filter_Alpha_Beta *self, float measurement, float d_t);

/**
 * @brief 按常速度模型向前外推 \f$\Delta t_{\mathrm{pred}} \ge 0\f$ 后的位置：
 * \f[
 * \hat{x}(t_k + \Delta t_{\mathrm{pred}}) = \hat{x}_k + \hat{v}_k \Delta t_{\mathrm{pred}}
 * \f]
 */
float Filter_Alpha_Beta_Predict_Position(const Struct_Filter_Alpha_Beta *self, float delta_t);
float Filter_Alpha_Beta_Get_Out(const Struct_Filter_Alpha_Beta *self);
float Filter_Alpha_Beta_Get_Position(const Struct_Filter_Alpha_Beta *self);
float Filter_Alpha_Beta_Get_Velocity(const Struct_Filter_Alpha_Beta *self);
bool Filter_Alpha_Beta_Get_Initialized_Flag(const Struct_Filter_Alpha_Beta *self);

typedef struct Struct_Filter_Alpha_Beta_Config
{
    float Tau;
    float D_T;
} Struct_Filter_Alpha_Beta_Config;

void Filter_Alpha_Beta_Default_Config(Struct_Filter_Alpha_Beta_Config *config);

#ifdef __cplusplus
}
#endif

#endif
