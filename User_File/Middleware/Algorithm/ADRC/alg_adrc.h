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

/** @brief 保留原 LESO 接口，观测状态和计算全部由 Struct_ESO_Second_Order 持有。 */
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
bool TD_Init(Struct_TD *self, float omega, float d_t);
bool TD_Reset(Struct_TD *self, float position);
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
bool LADRC_Second_Order_Init(Struct_LADRC_Second_Order *self, float b0, float omega_o, float omega_c, float out_max, float d_t);
bool LADRC_Second_Order_Reset(Struct_LADRC_Second_Order *self, float position, float velocity);
void LADRC_Second_Order_Set_Ref(Struct_LADRC_Second_Order *self, float position, float velocity);
bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback(Struct_LADRC_Second_Order *self, float measurement);
bool LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback_With_Input(Struct_LADRC_Second_Order *self, float measurement, float applied_input);

#ifdef __cplusplus
}
#endif

#endif
