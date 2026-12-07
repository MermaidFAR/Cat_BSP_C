/**
 * @file alg_adrc.h
 * @brief 二阶 LADRC、线性跟踪微分器和旧 LESO 接口。
 */

#ifndef ALG_ADRC_H
#define ALG_ADRC_H

#include "alg_eso.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @brief 保留原 LESO 接口，观测状态和计算全部由 Struct_ESO_Second_Order 持有。
 * @details 针对二阶对象 \f$ \ddot{y} = b_0 u + f \f$，估计扩张状态
 * \f$ (z_1, z_2, z_3) \approx (y, \dot{y}, f) \f$ 与等效扰动补偿量
 * \f$ u_{\mathrm{comp}} = z_3 / b_0 \f$。
 */
typedef struct Struct_LESO_Second_Order
{
    Struct_ESO_Second_Order ESO;
} Struct_LESO_Second_Order;

float LESO_Second_Order_Get_Z1(const Struct_LESO_Second_Order *self);
float LESO_Second_Order_Get_Z2(const Struct_LESO_Second_Order *self);
float LESO_Second_Order_Get_Z3(const Struct_LESO_Second_Order *self);
float LESO_Second_Order_Get_Compensation(const Struct_LESO_Second_Order *self);
bool LESO_Second_Order_Init(Struct_LESO_Second_Order *self, float b0, float omega_o, float d_t);
bool LESO_Second_Order_Reset(Struct_LESO_Second_Order *self, float position, float velocity);
bool LESO_Second_Order_Update(Struct_LESO_Second_Order *self, float measurement, float applied_input);

/**
 * @brief 临界阻尼线性跟踪微分器，按零阶保持精确离散。
 * @details omega 单位 rad/s，d_t 单位 s。位置与 target 同单位，速度为该单位每秒。
 * 降低 omega 可平滑目标和目标速度，代价是更大的跟踪滞后。Init 后使用 Reset
 * 对齐初始目标。Update 失败时保留上一组有效输出。
 *
 * 连续原型为临界阻尼二阶系统：
 * \f[
 * \ddot{x}_1 = \omega^2 (r - x_1) - 2 \omega \dot{x}_1, \qquad x_2 = \dot{x}_1
 * \f]
 * 零阶保持离散递推（\f$ \Delta t = d\_t \f$，\f$ p = e^{-\omega \Delta t} \f$）：
 * \f[
 * \begin{aligned}
 * e_k &= r_k - x_{1,k} \\
 * x_{1,k+1} &= x_{1,k} + g_p e_k + g_{pv} x_{2,k} \\
 * x_{2,k+1} &= g_{vv} x_{2,k} + g_v e_k
 * \end{aligned}
 * \f]
 * 其中 \f$ g_p = 1 - (1 + \omega \Delta t) p \f$，\f$ g_{pv} = \Delta t\, p \f$，
 * \f$ g_v = \omega^2 \Delta t\, p \f$，\f$ g_{vv} = (1 - \omega \Delta t) p \f$。
 */
typedef struct Struct_TD
{
    float Position_Gain;
    float Position_From_Velocity;
    float Velocity_Gain;
    float Velocity_Retention;
    float Position;
    float Velocity;
} Struct_TD;

float TD_Get_Position(const Struct_TD *self);
float TD_Get_Velocity(const Struct_TD *self);
/**
 * @brief 初始化线性跟踪微分器的零阶保持离散系数。
 * @details 令 \f$ \alpha = \omega \Delta t \f$、\f$ p = e^{-\alpha} \f$，配置状态转移增益
 * \f$ g_p = 1 - (1 + \alpha)p \f$、\f$ g_{pv} = \Delta t\, p \f$、
 * \f$ g_v = \omega \alpha p \f$、\f$ g_{vv} = (1 - \alpha)p \f$。
 */
bool TD_Init(Struct_TD *self, float omega, float d_t);
bool TD_Reset(Struct_TD *self, float position);
/**
 * @brief 按目标值 \f$ r_k \f$ 执行一步跟踪微分更新。
 * \f[
 * \begin{aligned}
 * x_{1,k+1} &= x_{1,k} + g_p (r_k - x_{1,k}) + g_{pv} x_{2,k} \\
 * x_{2,k+1} &= g_{vv} x_{2,k} + g_v (r_k - x_{1,k})
 * \end{aligned}
 * \f]
 */
bool TD_Update(Struct_TD *self, float target);

/**
 * @brief LESO 和带宽参数化反馈组成的二阶 LADRC。
 * @details b0 单位同 LESO，omega_o、omega_c 为 rad/s，d_t 为 s，out_max 与 u 同单位。
 * 辨识 b0，先以较低 omega_c 闭环试调，再以约 3 倍 omega_c 为 omega_o 起点，
 * 根据噪声、滞后和饱和情况调整。离散反馈在理想双积分模型上的两个闭环极点为
 * exp(-omega_c * d_t)。Set_Ref 可传入 TD/轨迹模块给出的同单位位置和速度。
 * Init 成功后使用。Init 和 Reset 后 Get_Out() 为零。单参数版本用上一周期本类输出进行观测，
 * 当输出经外部限幅或覆盖时，使用双参数版本传入上一周期实际施加的控制量。
 * 数值异常时返回 false 且清零本周期输出。单一调用上下文使用。
 *
 * 设 \f$ \delta_c = 1 - e^{-\omega_c \Delta t} \f$，离散双积分极点配置反馈增益（已折入 \f$ 1 / b_0 \f$）为：
 * \f[
 * k_p = \frac{\delta_c^2}{b_0 \Delta t^2}, \qquad
 * k_d = \frac{\delta_c \left(2 - \frac{1}{2}\delta_c\right)}{b_0 \Delta t}
 * \f]
 * 结合 LESO 状态估计 \f$ (z_1, z_2, z_3) \f$ 与参考 \f$ (r, \dot{r}) \f$，控制律与输出限幅为：
 * \f[
 * u_k = \operatorname{clip}\!\left(k_p (r_k - z_{1,k}) + k_d (\dot{r}_k - z_{2,k}) - \frac{z_{3,k}}{b_0},\; -u_{\max},\; u_{\max}\right)
 * \f]
 * @see https://engagedscholarship.csuohio.edu/enece_facpub/528/
 * @see https://doi.org/10.1007/978-3-031-72687-3
 */
typedef struct Struct_LADRC_Second_Order
{
    Struct_LESO_Second_Order Observer;
    float K_Position;
    float K_Velocity;
    float Out_Max;
    float Ref_Position;
    float Ref_Velocity;
    float Out;
} Struct_LADRC_Second_Order;

float LADRC_Second_Order_Get_Out(const Struct_LADRC_Second_Order *self);
const Struct_LESO_Second_Order *LADRC_Second_Order_Get_Observer(const Struct_LADRC_Second_Order *self);
/**
 * @brief 初始化二阶 LADRC 离散状态反馈增益与内置 LESO。
 * @details 令 \f$ \delta_c = 1 - e^{-\omega_c \Delta t} \f$，
 * 计算 \f$ k_p = \frac{\delta_c^2}{b_0 \Delta t^2} \f$ 与
 * \f$ k_d = \frac{\delta_c (2 - \delta_c / 2)}{b_0 \Delta t} \f$。
 */
bool LADRC_Second_Order_Init(Struct_LADRC_Second_Order *self, float b0, float omega_o, float omega_c, float out_max, float d_t);
bool LADRC_Second_Order_Reset(Struct_LADRC_Second_Order *self, float position, float velocity);
void LADRC_Second_Order_Set_Ref(Struct_LADRC_Second_Order *self, float position, float velocity);
/**
 * @brief 使用上一周期自身输出 \f$ u_{k-1} = \mathrm{Out} \f$ 执行一次观测与控制计算。
 */
bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback(Struct_LADRC_Second_Order *self, float measurement);
/**
 * @brief 使用外部传入的实际施加控制量 \f$ u_{k-1} \f$ 执行一次观测与控制计算。
 * \f[
 * u_k = \operatorname{clip}\!\left(k_p (r_k - z_{1,k}) + k_d (\dot{r}_k - z_{2,k}) - \frac{z_{3,k}}{b_0},\; -u_{\max},\; u_{\max}\right)
 * \f]
 */
bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback_With_Input(Struct_LADRC_Second_Order *self, float measurement, float applied_input);

#ifdef __cplusplus
}
#endif

#endif
