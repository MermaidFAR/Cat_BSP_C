/** @file alg_adrc.c */

#include "alg_adrc.h"

#include "alg_basic.h"

float LESO_Second_Order_Get_Z1(const Struct_LESO_Second_Order *self)
{
    return ESO_Second_Order_Get_Position(&self->ESO);
}

float LESO_Second_Order_Get_Z2(const Struct_LESO_Second_Order *self)
{
    return ESO_Second_Order_Get_Velocity(&self->ESO);
}

float LESO_Second_Order_Get_Z3(const Struct_LESO_Second_Order *self)
{
    return ESO_Second_Order_Get_Disturbance(&self->ESO);
}

float LESO_Second_Order_Get_Compensation(const Struct_LESO_Second_Order *self)
{
    return ESO_Second_Order_Get_Compensation(&self->ESO);
}

bool LESO_Second_Order_Init(Struct_LESO_Second_Order *self, float b0, float omega_o, float d_t)
{
    return ESO_Second_Order_Init(&self->ESO, b0, omega_o, d_t);
}

bool LESO_Second_Order_Reset(Struct_LESO_Second_Order *self, float position, float velocity)
{
    return ESO_Second_Order_Try_Reset(&self->ESO, position, velocity);
}

bool LESO_Second_Order_Update(Struct_LESO_Second_Order *self, float measurement, float applied_input)
{
    return ESO_Second_Order_Update(&self->ESO, measurement, applied_input);
}

float TD_Get_Position(const Struct_TD *self)
{
    return self->Position;
}

float TD_Get_Velocity(const Struct_TD *self)
{
    return self->Velocity;
}

/**
 * @brief 计算临界阻尼线性 TD 的零阶保持精确离散系数。
 * @details 令 \f$ \alpha = \omega \Delta t \f$，\f$ p = e^{-\alpha} \f$：
 * \f[
 * \begin{aligned}
 * g_p &=
 * \begin{cases}
 * \alpha^2 \left(\dfrac{1}{2} - \dfrac{\alpha}{3} + \dfrac{\alpha^2}{8}\right), & \alpha < 0.01 \\
 * \left(1 - e^{-\alpha}\right) - \alpha p, & \alpha \ge 0.01
 * \end{cases} \\
 * g_{pv} &= \Delta t\, p, \qquad g_v = \omega \alpha p, \qquad g_{vv} = (1 - \alpha) p
 * \end{aligned}
 * \f]
 */
bool TD_Init(Struct_TD *self, float omega, float d_t)
{
    if (!isfinite(omega) || omega <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega * d_t;
    if (!isfinite(bandwidth_step) || bandwidth_step <= 0.0f)
    {
        return false;
    }

    const float pole = expf(-bandwidth_step);
    const float scaled_pole = bandwidth_step * pole;
    // 小步长下以级数计算 1 - (1 + omega*d_t)*pole，避免相近数相减。
    const float position_gain = bandwidth_step < 0.01f
                                    ? bandwidth_step * bandwidth_step *
                                          (0.5f - bandwidth_step * (1.0f / 3.0f - bandwidth_step * 0.125f))
                                    : -expm1f(-bandwidth_step) - scaled_pole;
    const float velocity_gain = omega * scaled_pole;
    if (position_gain <= 0.0f || !isfinite(velocity_gain))
    {
        return false;
    }
    self->Position_Gain = position_gain;
    self->Position_From_Velocity = d_t * pole;
    self->Velocity_Gain = velocity_gain;
    self->Velocity_Retention = pole - scaled_pole;
    return TD_Reset(self, 0.0f);
}

bool TD_Reset(Struct_TD *self, float position)
{
    if (!isfinite(position))
    {
        return false;
    }
    self->Position = position;
    self->Velocity = 0.0f;
    return true;
}

/**
 * @brief 执行一步线性跟踪微分器离散状态更新。
 * \f[
 * \begin{aligned}
 * e_k &= r_k - x_{1,k} \\
 * x_{1,k+1} &= x_{1,k} + g_p e_k + g_{pv} x_{2,k} \\
 * x_{2,k+1} &= g_{vv} x_{2,k} + g_v e_k
 * \end{aligned}
 * \f]
 */
bool TD_Update(Struct_TD *self, float target)
{
    const float error = target - self->Position;
    const float position = self->Position + (self->Position_Gain * error + self->Position_From_Velocity * self->Velocity);
    const float velocity = self->Velocity_Retention * self->Velocity + self->Velocity_Gain * error;
    if (!isfinite(position) || !isfinite(velocity))
    {
        return false;
    }
    self->Position = position;
    self->Velocity = velocity;
    return true;
}

float LADRC_Second_Order_Get_Out(const Struct_LADRC_Second_Order *self)
{
    return self->Out;
}

const Struct_LESO_Second_Order *LADRC_Second_Order_Get_Observer(const Struct_LADRC_Second_Order *self)
{
    return &self->Observer;
}

/**
 * @brief 初始化二阶 LADRC 离散极点配置反馈增益与内置二阶 LESO。
 * @details 令 \f$ \delta_c = 1 - e^{-\omega_c \Delta t} \f$，\f$ \rho_c = \delta_c / \Delta t \f$：
 * \f[
 * k_p = \frac{\rho_c^2}{b_0} = \frac{\delta_c^2}{b_0 \Delta t^2}, \qquad
 * k_d = \frac{\rho_c (2 - 0.5 \delta_c)}{b_0} = \frac{\delta_c (2 - 0.5 \delta_c)}{b_0 \Delta t}
 * \f]
 */
bool LADRC_Second_Order_Init(Struct_LADRC_Second_Order *self, float b0, float omega_o, float omega_c, float out_max, float d_t)
{
    if (!isfinite(b0) || b0 == 0.0f || !isfinite(omega_c) || omega_c <= 0.0f ||
        !isfinite(out_max) || out_max <= 0.0f || !isfinite(d_t) || d_t <= 0.0f)
    {
        return false;
    }
    const float bandwidth_step = omega_c * d_t;
    const float pole_distance = -expm1f(-bandwidth_step);
    const float rate = pole_distance / d_t;
    // 为零阶保持双积分模型配置重复离散极点，同时折入 1/b0。
    const float k_position = (rate / b0) * rate;
    const float k_velocity = (rate / b0) * (2.0f - 0.5f * pole_distance);
    if (!isfinite(bandwidth_step) || !isfinite(k_position) || k_position == 0.0f ||
        !isfinite(k_velocity) || k_velocity == 0.0f || !LESO_Second_Order_Init(&self->Observer, b0, omega_o, d_t))
    {
        return false;
    }

    self->K_Position = k_position;
    self->K_Velocity = k_velocity;
    self->Out_Max = out_max;
    self->Ref_Position = 0.0f;
    self->Ref_Velocity = 0.0f;
    self->Out = 0.0f;
    return true;
}

bool LADRC_Second_Order_Reset(Struct_LADRC_Second_Order *self, float position, float velocity)
{
    if (!LESO_Second_Order_Reset(&self->Observer, position, velocity))
    {
        return false;
    }
    LADRC_Second_Order_Set_Ref(self, position, 0.0f);
    self->Out = 0.0f;
    return true;
}

void LADRC_Second_Order_Set_Ref(Struct_LADRC_Second_Order *self, float position, float velocity)
{
    self->Ref_Position = position;
    self->Ref_Velocity = velocity;
}

bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback(Struct_LADRC_Second_Order *self, float measurement)
{
    return LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback_With_Input(self, measurement, self->Out);
}

/**
 * @brief 更新二阶 LESO 并计算二阶 LADRC 控制输出。
 * \f[
 * \begin{aligned}
 * u_{\mathrm{cmd},k} &= k_p (r_k - z_{1,k}) + k_d (\dot{r}_k - z_{2,k}) - \frac{z_{3,k}}{b_0} \\
 * u_k &= \operatorname{clip}\!\left(u_{\mathrm{cmd},k},\; -u_{\max},\; u_{\max}\right)
 * \end{aligned}
 * \f]
 */
bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback_With_Input(Struct_LADRC_Second_Order *self, float measurement, float applied_input)
{
    if (!LESO_Second_Order_Update(&self->Observer, measurement, applied_input))
    {
        self->Out = 0.0f;
        return false;
    }
    const float command = self->K_Position * (self->Ref_Position - LESO_Second_Order_Get_Z1(&self->Observer)) +
                          self->K_Velocity * (self->Ref_Velocity - LESO_Second_Order_Get_Z2(&self->Observer)) - LESO_Second_Order_Get_Compensation(&self->Observer);
    if (!isfinite(command))
    {
        self->Out = 0.0f;
        return false;
    }
    self->Out = Basic_Math_Constrain_f32(command, -self->Out_Max, self->Out_Max);
    return true;
}
