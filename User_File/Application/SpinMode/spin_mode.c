#include "spin_mode.h"
#include "alg_basic.h"
#include <math.h>

void SpinMode_Default_Config(SpinConfig_t *config)
{
    *config = (SpinConfig_t){.mode = SPIN_MODE_GIMBAL_FOLLOW};
}

bool SpinMode_Init(Struct_SpinMode *self, const SpinConfig_t *config)
{
    SpinConfig_t default_config;
    if (config == NULL)
    {
        SpinMode_Default_Config(&default_config);
        config = &default_config;
    }
    if (Basic_Math_Is_Invalid_Float(config->zero_point) ||
        (unsigned) config->mode > SPIN_MODE_CHASSIS_FOLLOW)
    {
        return false;
    }

    /* 角度均为 rad；初始化 self->theta = self->zero_point，使初始校准相对角为 0。 */
    self->zero_point = Basic_Math_Modulus_Normalization(config->zero_point, 2.0f * PI);
    self->world_angle = 0.0f;
    self->theta = self->zero_point;
    self->x_target = 0.0f;
    self->y_target = 0.0f;
    self->w_target = 0.0f;
    self->Output = (SpinOutput_t){0};
    FSM_Init(&self->SpinMode_FSM, self->Status_Buf, 3, (uint8_t) config->mode);
    return true;
}

void SpinMode_Set_WorldTarget(Struct_SpinMode *self, float target_angle)
{
    self->world_angle = target_angle;
}

void SpinMode_Set_theta(Struct_SpinMode *self, float measured_theta)
{
    self->theta = measured_theta;
}

void SpinMode_Set_MoveTarget(Struct_SpinMode *self, float vx, float vy, float vw)
{
    self->x_target = vx;
    self->y_target = vy;
    self->w_target = vw;
}

void SpinMode_Set_Spin_Mode(Struct_SpinMode *self, SpinMode_e mode)
{
    if ((unsigned) mode > SPIN_MODE_CHASSIS_FOLLOW ||
        mode == SpinMode_Get_Spin_Mode(self))
    {
        return;
    }
    FSM_Set_Status(&self->SpinMode_FSM, (uint8_t) mode);
}

/**
 * @brief 执行云台系到车体系速度旋转与相对角速度前馈补偿
 *
 * \f[
 * \Delta\theta = \operatorname{wrap}_{[-\pi,\ \pi)}(\theta - \theta_0), \qquad
 * \begin{bmatrix} x \\ y \end{bmatrix} =
 * \begin{bmatrix} \cos\Delta\theta & -\sin\Delta\theta \\ \sin\Delta\theta & \cos\Delta\theta \end{bmatrix}
 * \begin{bmatrix} v_x \\ v_y \end{bmatrix}, \qquad
 * w = v_w
 * \f]
 */
void SpinMode_TIM_Calculate_PeriodElapsedCallback(Struct_SpinMode *self)
{
    FSM_TIM_Calculate_PeriodElapsedCallback(&self->SpinMode_FSM);
    /* rad；云台朝向减底盘朝向，扣除零偏并取最短角，正值表示云台在底盘左侧。 */
    const float relative_angle = Basic_Math_Modulus_Normalization(self->theta - self->zero_point, 2.0f * PI);
    /* m/s；[x, y] = R(relative_angle) * [vx, vy]，从云台坐标系转到底盘坐标系。 */
    const float cosine = cosf(relative_angle);
    const float sine = sinf(relative_angle);
    self->Output.x = cosine * self->x_target - sine * self->y_target;
    self->Output.y = sine * self->x_target + cosine * self->y_target;
    /* rad/s；所有模式均直通上层的角速度指令，不在本模块由角度误差生成速度。 */
    self->Output.w = self->w_target;

    switch (SpinMode_Get_Spin_Mode(self))
    {
    case SPIN_MODE_GIMBAL_FOLLOW:
        self->Output.forward = 0.0f;
        break;
    case SPIN_MODE_GIMBAL_LOCK:
    case SPIN_MODE_CHASSIS_FOLLOW:
        /* rad/s；世界角速度 = 底盘角速度 + 相对角速度，因此相对速度目标补偿 -vw。 */
        self->Output.forward = -self->Output.w;
        break;
    }
}

SpinOutput_t SpinMode_Get_Output(const Struct_SpinMode *self)
{
    return self->Output;
}

SpinMode_e SpinMode_Get_Spin_Mode(const Struct_SpinMode *self)
{
    return (SpinMode_e) FSM_Get_Now_Status_Serial(&self->SpinMode_FSM);
}

float SpinMode_Get_WorldTarget(const Struct_SpinMode *self)
{
    return self->world_angle;
}
