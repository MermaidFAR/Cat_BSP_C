/** @file alg_eso.c */

#include "alg_eso.h"
#include <math.h>

static bool ESO_Get_Pole_Distance(float b0, float omega_o, float d_t, float *inverse, float *pole_distance)
{
    if (!isfinite(b0) || b0 == 0.0f || !isfinite(omega_o) || omega_o <= 0.0f ||
        !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega_o * d_t;
    if (!isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    *inverse = 1.0f / b0;
    *pole_distance = -expm1f(-bandwidth_step);
    // 按 1-p 校验，保留小步长的有效位。p 在 [0, 1) 时离散极点稳定。
    return isfinite(*inverse) && *pole_distance > 0.0f && *pole_distance <= 1.0f;
}

void ESO_First_Order_Set_Now(Struct_ESO_First_Order *self, float now_y)
{
    self->Now = now_y;
}

void ESO_First_Order_Set_Input(Struct_ESO_First_Order *self, float last_u)
{
    self->Input = last_u;
}

float ESO_First_Order_Get_State(const Struct_ESO_First_Order *self)
{
    return self->Z1;
}

float ESO_First_Order_Get_Disturbance(const Struct_ESO_First_Order *self)
{
    return self->Z2;
}

float ESO_First_Order_Get_Compensation(const Struct_ESO_First_Order *self)
{
    return self->Compensation;
}

/**
 * @brief 计算一阶离散当前观测器增益（\f$ \delta_o = 1 - e^{-\omega_o \Delta t} \f$）。
 * \f[
 * L_1 = \delta_o (2 - \delta_o), \qquad L_2 = \frac{\delta_o^2}{\Delta t}
 * \f]
 */
bool ESO_First_Order_Init(Struct_ESO_First_Order *self, float b0, float omega_o, float d_t)
{
    float inverse;
    float pole_distance;
    if (!ESO_Get_Pole_Distance(b0, omega_o, d_t, &inverse, &pole_distance))
    {
        return false;
    }

    const float l1 = pole_distance * (2.0f - pole_distance);
    const float l2 = pole_distance * (pole_distance / d_t);
    if (!isfinite(l2) || l2 <= 0.0f)
    {
        return false;
    }

    self->B0 = b0;
    self->B0_Inverse = inverse;
    self->D_T = d_t;
    self->L1 = l1;
    self->L2 = l2;
    ESO_First_Order_Reset(self, 0.0f);
    return true;
}

void ESO_First_Order_Reset(Struct_ESO_First_Order *self, float initial_y)
{
    if (!isfinite(initial_y))
    {
        return;
    }
    self->Now = initial_y;
    self->Input = 0.0f;
    self->Z1 = initial_y;
    self->Z2 = 0.0f;
    self->Compensation = 0.0f;
}

/**
 * @brief 一阶 ESO 零阶保持预测与当前测量校正更新。
 * \f[
 * \begin{aligned}
 * \hat{y}_k &= z_{1,k-1} + (z_{2,k-1} + b_0 u_{k-1})\Delta t, \qquad e_k = y_k - \hat{y}_k \\
 * z_{1,k} &= \hat{y}_k + L_1 e_k, \qquad z_{2,k} = z_{2,k-1} + L_2 e_k, \qquad u_{\mathrm{comp},k} = z_{2,k} b_0^{-1}
 * \end{aligned}
 * \f]
 */
void ESO_First_Order_TIM_Calculate_PeriodElapsedCallback(Struct_ESO_First_Order *self)
{
    const float predicted = self->Z1 + (self->Z2 + self->B0 * self->Input) * self->D_T;
    const float error = self->Now - predicted;
    const float z1 = predicted + self->L1 * error;
    const float z2 = self->Z2 + self->L2 * error;
    const float compensation = z2 * self->B0_Inverse;
    if (!isfinite(z1) || !isfinite(z2) || !isfinite(compensation))
    {
        return;
    }
    self->Z1 = z1;
    self->Z2 = z2;
    self->Compensation = compensation;
}

void ESO_Second_Order_Set_Now(Struct_ESO_Second_Order *self, float now_y)
{
    self->Now = now_y;
}

void ESO_Second_Order_Set_Input(Struct_ESO_Second_Order *self, float last_u)
{
    self->Input = last_u;
}

float ESO_Second_Order_Get_Position(const Struct_ESO_Second_Order *self)
{
    return self->Z1;
}

float ESO_Second_Order_Get_Velocity(const Struct_ESO_Second_Order *self)
{
    return self->Z2;
}

float ESO_Second_Order_Get_Disturbance(const Struct_ESO_Second_Order *self)
{
    return self->Z3;
}

float ESO_Second_Order_Get_Compensation(const Struct_ESO_Second_Order *self)
{
    return self->Compensation;
}

/**
 * @brief 计算二阶离散当前观测器增益（\f$ \delta_o = 1 - e^{-\omega_o \Delta t} \f$，\f$ p = 1 - \delta_o \f$）。
 * \f[
 * L_1 = \delta_o (1 + p + p^2), \qquad
 * L_2 = \frac{3}{2}\,\frac{\delta_o^2 (1 + p)}{\Delta t}, \qquad
 * L_3 = \frac{\delta_o^3}{\Delta t^2}
 * \f]
 */
bool ESO_Second_Order_Init(Struct_ESO_Second_Order *self, float b0, float omega_o, float d_t)
{
    float inverse;
    float pole_distance;
    if (!ESO_Get_Pole_Distance(b0, omega_o, d_t, &inverse, &pole_distance))
    {
        return false;
    }

    const float pole = 1.0f - pole_distance;
    const float rate = pole_distance / d_t;
    const float l1 = pole_distance * (1.0f + pole + pole * pole);
    const float l2 = (1.5f * rate) * (pole_distance * (1.0f + pole));
    const float l3 = (rate * pole_distance) * rate;
    if (!isfinite(l2) || l2 <= 0.0f || !isfinite(l3) || l3 <= 0.0f)
    {
        return false;
    }

    self->B0 = b0;
    self->B0_Inverse = inverse;
    self->D_T = d_t;
    self->L1 = l1;
    self->L2 = l2;
    self->L3 = l3;
    return ESO_Second_Order_Try_Reset(self, 0.0f, 0.0f);
}

void ESO_Second_Order_Reset(Struct_ESO_Second_Order *self, float initial_y, float initial_dy)
{
    (void) ESO_Second_Order_Try_Reset(self, initial_y, initial_dy);
}

bool ESO_Second_Order_Try_Reset(Struct_ESO_Second_Order *self, float initial_y, float initial_dy)
{
    if (!isfinite(initial_y) || !isfinite(initial_dy))
    {
        return false;
    }
    self->Now = initial_y;
    self->Input = 0.0f;
    self->Z1 = initial_y;
    self->Z2 = initial_dy;
    self->Z3 = 0.0f;
    self->Compensation = 0.0f;
    return true;
}

void ESO_Second_Order_TIM_Calculate_PeriodElapsedCallback(Struct_ESO_Second_Order *self)
{
    (void) ESO_Second_Order_Update(self, self->Now, self->Input);
}

/**
 * @brief 二阶 ESO 零阶保持预测与当前测量校正更新。
 * \f[
 * \begin{aligned}
 * \Delta v_k &= (z_{3,k-1} + b_0 u_{k-1})\Delta t \\
 * \hat{y}_k &= z_{1,k-1} + \Delta t\left(z_{2,k-1} + \frac{1}{2}\Delta v_k\right), \qquad e_k = y_k - \hat{y}_k \\
 * z_{1,k} &= \hat{y}_k + L_1 e_k, \qquad
 * z_{2,k} = z_{2,k-1} + \Delta v_k + L_2 e_k, \qquad
 * z_{3,k} = z_{3,k-1} + L_3 e_k, \qquad
 * u_{\mathrm{comp},k} = z_{3,k} b_0^{-1}
 * \end{aligned}
 * \f]
 */
bool ESO_Second_Order_Update(Struct_ESO_Second_Order *self, float measurement, float applied_input)
{
    // 对区间 [k-1, k] 做零阶保持预测，再用当前测量校正。
    const float delta_velocity = (self->Z3 + self->B0 * applied_input) * self->D_T;
    const float predicted_position = self->Z1 + self->D_T * (self->Z2 + 0.5f * delta_velocity);
    const float error = measurement - predicted_position;
    const float z1 = predicted_position + self->L1 * error;
    const float z2 = self->Z2 + delta_velocity + self->L2 * error;
    const float z3 = self->Z3 + self->L3 * error;
    const float compensation = z3 * self->B0_Inverse;
    if (!isfinite(z1) || !isfinite(z2) || !isfinite(z3) || !isfinite(compensation))
    {
        return false;
    }
    self->Z1 = z1;
    self->Z2 = z2;
    self->Z3 = z3;
    self->Compensation = compensation;
    return true;
}

void ESO_Default_Config(Struct_ESO_Config *cfg)
{
    *cfg = (Struct_ESO_Config){.D_T = 0.001f};
}
