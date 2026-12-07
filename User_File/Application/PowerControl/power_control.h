#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H

#include "alg_rls.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define POWER_CONTROL_MAX_MOTORS 4

    typedef struct Struct_PowerControlConfig
    {
        uint8_t motor_count;
        float static_power_w;
        float friction_coefficient;
        float copper_coefficient;
        float reserve_power_w;
        bool enable_rls;
        float rls_forgetting_factor;
        float rls_initial_covariance;
        float friction_coefficient_max;
        float copper_coefficient_max;
    } PowerControlConfig_t;

    typedef struct Struct_PowerControlInput
    {
        float desired_torque_nm[POWER_CONTROL_MAX_MOTORS];
        float speed_rad_s[POWER_CONTROL_MAX_MOTORS];
        float power_limit_w;
    } PowerControlInput_t;

    typedef struct Struct_PowerControlOutput
    {
        float torque_nm[POWER_CONTROL_MAX_MOTORS];
        float estimated_power_w;
        float scale;
        bool limited;
        bool budget_below_baseline;
    } PowerControlOutput_t;

    /**
     * @brief 底盘功率模型与统一力矩限幅；无硬件、任务或动态内存依赖。
     * @details 输入力矩为电机输出轴 N·m，速度为同轴 rad/s，功率为 W。
     * 先用不小于零的机械功率、转速摩擦项和力矩平方项预测总功率，再以共同系数缩放目标力矩。
     * 在线估计值不会将两个损耗系数降到初始化基线以下。
     * 调用方负责电机协议单位转换、功率预算来源、采样时序及实际命令发送。
     * 每个控制周期必须提供一帧新输入；无效输入或计算失败时输出清零。
     * 所有接口由同一执行上下文调用，或由调用方同步保护。
     *
     * 功率预测与统一缩放模型（对第 \f$i\f$ 台电机目标力矩 \f$\tau_i\f$、转速 \f$\omega_i\f$）：
     * \f[
     * \begin{aligned}
     * P(s) &= P_{\mathrm{base}} + b\,s + a\,s^2, \qquad \tau_i^{\mathrm{out}} = s\,\tau_i,\quad s \in [0, 1] \\
     * a &= k_c \sum_{i=1}^{N} \tau_i^2, \qquad b = \sum_{i=1}^{N} \max(0,\, \tau_i \omega_i) \\
     * P_{\mathrm{base}} &= P_0 + k_f \sum_{i=1}^{N} |\omega_i|, \qquad
     * P_{\mathrm{avail}} = \max(0,\, P_{\mathrm{limit}} - P_{\mathrm{res}})
     * \end{aligned}
     * \f]
     * 超功率（\f$a + b + P_{\mathrm{base}} > P_{\mathrm{avail}} > P_{\mathrm{base}}\f$）时，令 \f$P_{\mathrm{rem}} = P_{\mathrm{avail}} - P_{\mathrm{base}}\f$，
     * 求解 \f$a s^2 + b s = P_{\mathrm{rem}}\f$ 的有理化正根：
     * \f[
     * s = \frac{2 P_{\mathrm{rem}}}{b + \sqrt{b^2 + 4 a P_{\mathrm{rem}}}}
     * \f]
     */
    typedef struct Struct_PowerControl
    {
        PowerControlConfig_t Config;
        PowerControlInput_t Input;
        PowerControlOutput_t Output;
        Struct_RLS Estimator;
        float Friction_Coefficient;
        float Copper_Coefficient;
        bool Initialized;
        bool Input_Ready;
    } Struct_PowerControl;

    /** @brief 清零模型参数并将 RLS 遗忘因子和初始协方差设为 1。
     *  调用 Init 前须设置实际电机数和正铜耗系数，并在启用辨识时设置系数上界。
     */
    void PowerControl_Default_Config(PowerControlConfig_t *config);

    bool PowerControl_Init(Struct_PowerControl *self, const PowerControlConfig_t *config);

    bool PowerControl_Set_Input(Struct_PowerControl *self, const PowerControlInput_t *input);

    bool PowerControl_TIM_Calculate_PeriodElapsedCallback(Struct_PowerControl *self);

    PowerControlOutput_t PowerControl_Get_Output(const Struct_PowerControl *self);

    /**
     * @brief 每帧新的、时间对齐的驱动功率样本最多调用一次，按速度与力矩平方的观测方向遗忘。
     *
     * 仅在所有电机满足 \f$\tau_i \omega_i \ge 0\f$ 且残余损耗非负时执行两维方向遗忘 RLS 拟合：
     * \f[
     * y = P_{\mathrm{meas}} - P_0 - \sum_{i=1}^{N} \tau_i \omega_i
     * \approx \begin{bmatrix} \sum_{i=1}^{N} |\omega_i| & \sum_{i=1}^{N} \tau_i^2 \end{bmatrix}
     * \begin{bmatrix} k_f \\ k_c \end{bmatrix}
     * \f]
     * 更新后按初始配置下界钳位：\f$k_f \leftarrow \max(k_{f,0}, \hat{k}_f)\f$、\f$k_c \leftarrow \max(k_{c,0}, \hat{k}_c)\f$。
     */
    bool PowerControl_Update_Identification(Struct_PowerControl *self, float measured_power_w, const float *actual_torque_nm,
                                            const float *speed_rad_s);

    void PowerControl_Reset_Identification(Struct_PowerControl *self);

    bool PowerControl_Get_Model_Coefficients(const Struct_PowerControl *self, float *friction, float *copper);

#ifdef __cplusplus
}
#endif

#endif
