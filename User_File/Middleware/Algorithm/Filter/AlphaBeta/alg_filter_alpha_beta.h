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

bool Filter_Alpha_Beta_Init(Struct_Filter_Alpha_Beta *self, float tau, float d_t);
bool Filter_Alpha_Beta_Init_Gain(Struct_Filter_Alpha_Beta *self, float alpha, float beta, float d_t);
void Filter_Alpha_Beta_Reset(Struct_Filter_Alpha_Beta *self);
void Filter_Alpha_Beta_Reset_State(Struct_Filter_Alpha_Beta *self, float position, float velocity);
void Filter_Alpha_Beta_Set_Now(Struct_Filter_Alpha_Beta *self, float now);
void Filter_Alpha_Beta_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Alpha_Beta *self);
bool Filter_Alpha_Beta_Update(Struct_Filter_Alpha_Beta *self, float measurement, float d_t);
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
