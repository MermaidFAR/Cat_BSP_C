/**
 * @file alg_filter_one_euro.h
 * @author zzm
 * @brief One Euro自适应低通滤波器
 */

#ifndef ALG_FILTER_ONE_EURO_H
#define ALG_FILTER_ONE_EURO_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 标量One Euro滤波器
 * @details Init成功后按固定周期输入有限测量值, 每个采样只计算一次。
 * 首帧直接对齐输入; 周期或参数改变时重新Init。
 * 算法采用作者2023年修正版: 速度估计使用当前输入与上次滤波输出之差。
 * 参考: https://gery.casiez.net/1euro/
 *
 * 记采样频率 \f$f_s = \frac{1}{\Delta t}\f$，一阶低通平滑系数函数为：
 * \f[
 * \alpha(f_c) = \frac{1}{1 + \dfrac{f_s}{2\pi f_c}}
 * \f]
 * 设最低截止频率为 \f$f_{c,\min} > 0\f$、速度增益系数为 \f$\beta \ge 0\f$、
 * 导数截止频率为 \f$f_{c,d} > 0\f$（对应固定系数 \f$\alpha_d = \alpha(f_{c,d})\f$），
 * 每步自适应更新方程为：
 * \f[
 * \begin{aligned}
 * \dot{x}_k &= (x_k - \hat{x}_{k-1}) f_s \\
 * \hat{\dot{x}}_k &= \hat{\dot{x}}_{k-1} + \alpha_d \bigl(\dot{x}_k - \hat{\dot{x}}_{k-1}\bigr) \\
 * f_{c,k} &= f_{c,\min} + \beta \lvert \hat{\dot{x}}_k \rvert \\
 * \alpha_k &= \frac{1}{1 + \dfrac{f_s}{2\pi f_{c,k}}} \\
 * \hat{x}_k &= \hat{x}_{k-1} + \alpha_k \bigl(x_k - \hat{x}_{k-1}\bigr)
 * \end{aligned}
 * \f]
 * 首帧有效样本或复位时直接对齐 \f$\hat{x}_0 = x_0,\; \hat{\dot{x}}_0 = 0\f$。
 */
typedef struct Struct_Filter_One_Euro
{
    /* 初始化相关常量 --------------------------------------------------------*/

    float Min_Cutoff_Frequency;
    float Beta;
    float Sampling_Frequency;
    float Derivative_Alpha;

    /* 内部变量 --------------------------------------------------------------*/

    float Now;
    float Derivative_Out;
    float Out;
    bool Initialized_Flag;
} Struct_Filter_One_Euro;

/**
 * @brief 配置固定采样周期 \f$\Delta t\f$ 与滤波参数，预计算 \f$f_s = 1 / \Delta t\f$
 *        及导数滤波系数 \f$\alpha_d = \bigl(1 + f_s / (2\pi f_{c,d})\bigr)^{-1}\f$。
 */
bool Filter_One_Euro_Init(Struct_Filter_One_Euro *self, float min_cutoff_frequency, float beta,
                          float derivative_cutoff_frequency, float d_t);
void Filter_One_Euro_Reset(Struct_Filter_One_Euro *self, float value);
float Filter_One_Euro_Get_Out(const Struct_Filter_One_Euro *self);
bool Filter_One_Euro_Get_Initialized_Flag(const Struct_Filter_One_Euro *self);
void Filter_One_Euro_Set_Now(Struct_Filter_One_Euro *self, float now);

/**
 * @brief 执行一次 One Euro 自适应低通更新（2023 修正版导数估计 \f$\dot{x}_k = (x_k - \hat{x}_{k-1}) f_s\f$）。
 */
void Filter_One_Euro_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_One_Euro *self);

typedef struct Struct_Filter_One_Euro_Config
{
    float Min_Cutoff_Frequency;
    float Beta;
    float Derivative_Cutoff_Frequency;
    float D_T;
} Struct_Filter_One_Euro_Config;

void Filter_One_Euro_Default_Config(Struct_Filter_One_Euro_Config *config);

#ifdef __cplusplus
}
#endif

#endif
