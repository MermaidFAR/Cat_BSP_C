/**
 * @file alg_eso.h
 * @brief 独立的一阶和二阶线性扩张状态观测器。
 */

#ifndef ALG_ESO_H
#define ALG_ESO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct Struct_ESO_Config
{
    float B0;
    float Omega_O;
    float D_T;
} Struct_ESO_Config;

void ESO_Default_Config(Struct_ESO_Config *cfg);

/**
 * @brief 一阶模型 y' = b0*u + f 的线性扩张状态观测器。
 * @details 速度环中 y、z1 的单位可为 rad/s，z2 是总扰动加速度（rad/s²）。
 * b0 是带符号的名义输入增益，单位为加速度每控制输入单位。omega_o 为 rad/s，
 * d_t 为 s。Get_Compensation() 返回 z2/b0，与实际控制输入 u 同单位。
 * 连续配置为 beta1 = 2*omega_o、beta2 = omega_o²。零阶保持预测加当前测量校正，
 * 两个观测误差极点均为 exp(-omega_o*d_t)。Init 校验正的有限带宽步长和离散增益。
 * 调参顺序为先辨识 b0 的符号和量级，低带宽起步，逐步加快观测，再按测量噪声回退。
 * Init 成功后以实测值 Reset，再按固定周期输入当前 y[k] 和上一周期实际施加的
 * 限幅后输入 u[k-1]。单一上下文使用。非有限的 Reset 参数或周期估计保留上次有效状态。
 *
 * 离散当前观测器增益（\f$ \delta_o = 1 - e^{-\omega_o \Delta t} \f$）：
 * \f[
 * L_1 = \delta_o (2 - \delta_o), \qquad L_2 = \frac{\delta_o^2}{\Delta t}
 * \f]
 * 零阶保持预测与当前测量校正递推：
 * \f[
 * \begin{aligned}
 * \hat{y}_k &= z_{1,k-1} + (z_{2,k-1} + b_0 u_{k-1})\Delta t, \qquad e_k = y_k - \hat{y}_k \\
 * z_{1,k} &= \hat{y}_k + L_1 e_k, \qquad z_{2,k} = z_{2,k-1} + L_2 e_k, \qquad u_{\mathrm{comp},k} = \frac{z_{2,k}}{b_0}
 * \end{aligned}
 * \f]
 */
typedef struct Struct_ESO_First_Order
{
    float B0;
    float B0_Inverse;
    float D_T;
    float L1;
    float L2;
    float Now;
    float Input;
    float Z1;
    float Z2;
    float Compensation;
} Struct_ESO_First_Order;

void ESO_First_Order_Set_Now(Struct_ESO_First_Order *self, float now_y);
void ESO_First_Order_Set_Input(Struct_ESO_First_Order *self, float last_u);
float ESO_First_Order_Get_State(const Struct_ESO_First_Order *self);
float ESO_First_Order_Get_Disturbance(const Struct_ESO_First_Order *self);
float ESO_First_Order_Get_Compensation(const Struct_ESO_First_Order *self);
/**
 * @brief 初始化一阶 ESO 离散观测器增益 \f$ L_1 = \delta_o(2 - \delta_o) \f$、\f$ L_2 = \delta_o^2 / \Delta t \f$。
 */
bool ESO_First_Order_Init(Struct_ESO_First_Order *self, float b0, float omega_o, float d_t);
void ESO_First_Order_Reset(Struct_ESO_First_Order *self, float initial_y);
/**
 * @brief 执行一阶 ESO 一步预测-校正更新并计算扰动补偿 \f$ z_{2,k} / b_0 \f$。
 */
void ESO_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_ESO_First_Order *self);

/**
 * @brief 二阶模型 y'' = b0*u + f 的线性扩张状态观测器。
 * @details y、z1 为位置（如 rad），z2 为速度（rad/s），z3 为总扰动加速度（rad/s²）。
 * b0 为加速度每控制输入单位的带符号名义增益，omega_o 为 rad/s，d_t 为 s。
 * Get_Compensation() 返回 z3/b0，上层从控制量减去它。连续配置为 beta1 = 3*omega_o、
 * beta2 = 3*omega_o²、beta3 = omega_o³。当前观测器的三个离散极点均为 exp(-omega_o*d_t)。
 * Init 成功后先用实测位置和速度对齐，再按一阶 ESO 的步骤由低到高调带宽并检查噪声。
 * 单一上下文使用。周期调用前设置当前测量 y[k] 和上一拍实际施加的输入 u[k-1]。
 * 需要检查数值状态时可改用 Update 和 Try_Reset，异常时返回 false 并保留有效估计。
 *
 * 离散当前观测器增益（\f$ \delta_o = 1 - e^{-\omega_o \Delta t} \f$，\f$ p = 1 - \delta_o = e^{-\omega_o \Delta t} \f$）：
 * \f[
 * L_1 = \delta_o (1 + p + p^2), \qquad
 * L_2 = \frac{3}{2}\,\frac{\delta_o^2 (1 + p)}{\Delta t}, \qquad
 * L_3 = \frac{\delta_o^3}{\Delta t^2}
 * \f]
 * 零阶保持预测与当前测量校正递推：
 * \f[
 * \begin{aligned}
 * \Delta v_k &= (z_{3,k-1} + b_0 u_{k-1})\Delta t, \qquad
 * \hat{y}_k = z_{1,k-1} + \Delta t\left(z_{2,k-1} + \frac{1}{2}\Delta v_k\right) \\
 * e_k &= y_k - \hat{y}_k, \qquad
 * z_{1,k} = \hat{y}_k + L_1 e_k, \qquad
 * z_{2,k} = z_{2,k-1} + \Delta v_k + L_2 e_k, \qquad
 * z_{3,k} = z_{3,k-1} + L_3 e_k, \qquad
 * u_{\mathrm{comp},k} = \frac{z_{3,k}}{b_0}
 * \end{aligned}
 * \f]
 */
typedef struct Struct_ESO_Second_Order
{
    float B0;
    float B0_Inverse;
    float D_T;
    float L1;
    float L2;
    float L3;
    float Now;
    float Input;
    float Z1;
    float Z2;
    float Z3;
    float Compensation;
} Struct_ESO_Second_Order;

void ESO_Second_Order_Set_Now(Struct_ESO_Second_Order *self, float now_y);
void ESO_Second_Order_Set_Input(Struct_ESO_Second_Order *self, float last_u);
float ESO_Second_Order_Get_Position(const Struct_ESO_Second_Order *self);
float ESO_Second_Order_Get_Velocity(const Struct_ESO_Second_Order *self);
float ESO_Second_Order_Get_Disturbance(const Struct_ESO_Second_Order *self);
float ESO_Second_Order_Get_Compensation(const Struct_ESO_Second_Order *self);
/**
 * @brief 初始化二阶 ESO 离散观测器增益 \f$ (L_1, L_2, L_3) \f$，使三个误差极点重合于 \f$ e^{-\omega_o \Delta t} \f$。
 */
bool ESO_Second_Order_Init(Struct_ESO_Second_Order *self, float b0, float omega_o, float d_t);
void ESO_Second_Order_Reset(Struct_ESO_Second_Order *self, float initial_y, float initial_dy);
bool ESO_Second_Order_Try_Reset(Struct_ESO_Second_Order *self, float initial_y, float initial_dy);
void ESO_Second_Order_TIM_Calculate_PeriodElapsedCallback(Struct_ESO_Second_Order *self);
/**
 * @brief 以当前测量 \f$ y_k \f$ 与上一周期输入 \f$ u_{k-1} \f$ 执行二阶 ESO 一步更新。
 */
bool ESO_Second_Order_Update(Struct_ESO_Second_Order *self, float measurement, float applied_input);

#ifdef __cplusplus
}
#endif

#endif
