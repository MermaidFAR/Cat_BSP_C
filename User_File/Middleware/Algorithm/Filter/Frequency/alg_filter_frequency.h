/**
 * @file alg_filter_frequency.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 频率滤波器
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-09-25 1.1 可自定义滤波器阶数
 *
 * @copyright Copyright (c) 2023
 *
 */

#ifndef ALG_FILTER_FREQUENCY_H
#define ALG_FILTER_FREQUENCY_H

#include "alg_basic.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif

extern const float FREQUENCY_FILTER_DEFAULT_SAMPLING_FREQUENCY;

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 滤波器类型
 *
 */
typedef enum Enum_Filter_Frequency_Type
{
    FILTER_FREQUENCY_TYPE_LOWPASS = 0,
    FILTER_FREQUENCY_TYPE_HIGHPASS,
    FILTER_FREQUENCY_TYPE_BANDPASS,
    FILTER_FREQUENCY_TYPE_BANDSTOP,
} Enum_Filter_Frequency_Type;

typedef enum Enum_Filter_Frequency_Window
{
    FILTER_FREQUENCY_WINDOW_RECTANGULAR = 0,
    FILTER_FREQUENCY_WINDOW_HAMMING,
    FILTER_FREQUENCY_WINDOW_HANN,
    FILTER_FREQUENCY_WINDOW_BLACKMAN,
} Enum_Filter_Frequency_Window;

/**
 * @brief 计算阶数为 \f$M\f$ 的对称窗函数权重 \f$w[n]\f$（\f$n = 0, 1, \dots, M\f$）。
 * @details 令 \f$\theta_n = \frac{2\pi n}{M}\f$，各窗函数定义为：
 * \f[
 * w[n] = \begin{cases}
 * 1, & \mathrm{Rectangular} \\
 * 0.54 - 0.46\cos\theta_n, & \mathrm{Hamming} \\
 * 0.5 - 0.5\cos\theta_n, & \mathrm{Hann} \\
 * 0.42 - 0.5\cos\theta_n + 0.08\cos(2\theta_n), & \mathrm{Blackman}
 * \end{cases}
 * \f]
 */
float FILTER_FREQUENCY_WINDOW_Value(Enum_Filter_Frequency_Window window,
                                    uint32_t index, uint32_t order);

/**
 * @brief Reusable, Frequency滤波器算法
 * @details Init成功后按固定周期输入有限采样值。Init、Reset与采样不得并发调用。
 * 对称系数的群延迟为阶数/(2*采样率), 更换窗函数不改变同阶群延迟。
 *
 * 设滤波器阶数为 \f$M\f$（抽头数 \f$M+1\f$），采样率为 \f$f_s\f$，对称群延迟为 \f$\tau_g = \frac{M}{2 f_s}\f$。
 * 归一化数字截止角频率为 \f$\omega_L = 2\pi \frac{f_L}{f_s}\f$、\f$\omega_H = 2\pi \frac{f_H}{f_s}\f$，
 * 令 \f$\delta_n = n - \frac{M}{2}\f$，\f$\mathrm{sinc}(x) = \frac{\sin x}{x}\f$，窗函数加权冲激响应为
 * \f$\tilde{h}[n] = w[n] \cdot h_{\mathrm{ideal}}[n]\f$：
 * \f[
 * h_{\mathrm{ideal}}[n] = \begin{cases}
 * \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L), & \mathrm{Lowpass} \\[6pt]
 * \mathrm{sinc}(\delta_n \pi) - \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H), & \mathrm{Highpass} \\[6pt]
 * \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H) - \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L), & \mathrm{Bandpass} \\[6pt]
 * \mathrm{sinc}(\delta_n \pi) + \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L) - \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H), & \mathrm{Bandstop}
 * \end{cases}
 * \f]
 * 在通带参考频率 \f$\omega_{\mathrm{ref}}\f$（低通/带阻为 \f$0\f$，高通为 \f$\pi\f$，带通为 \f$\frac{\omega_L+\omega_H}{2}\f$）
 * 上进行单位增益归一化：
 * \f[
 * h[n] = \frac{\tilde{h}[n]}{G(\omega_{\mathrm{ref}})}, \qquad
 * G(\omega_{\mathrm{ref}}) = \sum_{n=0}^{M} \tilde{h}[n] \cos(\delta_n \omega_{\mathrm{ref}})
 * \f]
 * 滤波输出由对称 FIR 卷积给出（\f$h[n] = h[M - n]\f$）：
 * \f[
 * y[k] = \sum_{n=0}^{M} h[n] \, x[k - M + n] = \sum_{n=0}^{M} h[n] \, x[k - n]
 * \f]
 */

typedef struct Struct_Filter_Frequency
{
    float *System_Function;
    float *Input_Signal;
    uint32_t Order;
    float Value_Constrain_Low;
    float Value_Constrain_High;
    Enum_Filter_Frequency_Type Filter_Frequency_Type;
    float Frequency_Low;
    float Frequency_High;
    float Sampling_Frequency;
    uint32_t Signal_Flag;
    float Out;
} Struct_Filter_Frequency;

#define ALG_FILTER_FREQUENCY_DEFINE(name, order)                                \
    static float name##_coefficients[(order) + 1], name##_samples[(order) + 1]; \
    static Struct_Filter_Frequency name = {name##_coefficients, name##_samples, (order), 0, 0, FILTER_FREQUENCY_TYPE_LOWPASS, 0, 0, 0, 0, 0}

typedef struct Struct_Filter_Frequency_Config
{
    float Value_Constrain_Low;
    float Value_Constrain_High;
    Enum_Filter_Frequency_Type Type;
    float Frequency_Low;
    float Frequency_High;
    float Sampling_Frequency;
    Enum_Filter_Frequency_Window Window;
} Struct_Filter_Frequency_Config;
void Filter_Frequency_Default_Config(Struct_Filter_Frequency_Config *cfg);

/**
 * @brief 设计窗函数法线性相位 FIR 滤波器系数并归一化通带增益。
 * @details 高通与带阻要求阶数 \f$M\f$ 为偶数；截止频率须满足 \f$0 < f < f_s / 2\f$（带通/带阻另须 \f$f_L < f_H\f$）。
 */
bool Filter_Frequency_Init(Struct_Filter_Frequency *self, float value_constrain_low, float value_constrain_high, Enum_Filter_Frequency_Type filter_frequency_type, float frequency_low, float frequency_high, float sampling_frequency, Enum_Filter_Frequency_Window window);
void Filter_Frequency_Reset(Struct_Filter_Frequency *self);

/**
 * @brief 执行一次 FIR 卷积计算，输出 \f$y[k] = \sum_{n=0}^{M} h[n]\,x[k - M + n]\f$。
 */
void Filter_Frequency_Calculate(Struct_Filter_Frequency *self);
float Filter_Frequency_Get_Out(const Struct_Filter_Frequency *self);

/**
 * @brief 写入当前采样值（当上下限不全为 0 时先执行 \f$\mathrm{clip}(x, x_{\min}, x_{\max})\f$ 限幅）并推进环形缓冲区。
 */
void Filter_Frequency_Set_Now(Struct_Filter_Frequency *self, float now);

#ifdef __cplusplus
}
#endif

#endif
