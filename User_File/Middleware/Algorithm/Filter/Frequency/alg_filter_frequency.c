/**
 * @file alg_filter_frequency.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 频率滤波器
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-09-25 1.1 可自定义滤波器阶数
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "alg_filter_frequency.h"

// 采样频率
const float FREQUENCY_FILTER_DEFAULT_SAMPLING_FREQUENCY = 1000.0f;

/**
 * @brief 计算对称窗权重, 调用前由Init验证类型与阶数
 * @details 令 \f$c_n = \cos\!\left(\frac{2\pi n}{M}\right)\f$（\f$n = 0, \dots, M\f$，端点处显式返回精确边界值）：
 * \f[
 * w[n] = \begin{cases}
 * 1, & \mathrm{Rectangular} \\
 * 0.54 - 0.46 c_n, & \mathrm{Hamming} \\
 * 0.5 - 0.5 c_n, & \mathrm{Hann} \\
 * 0.42 - 0.5 c_n + 0.08(2 c_n^2 - 1), & \mathrm{Blackman}
 * \end{cases}
 * \f]
 */
float FILTER_FREQUENCY_WINDOW_Value(Enum_Filter_Frequency_Window window,
                                    uint32_t index, uint32_t order)
{
    if (window == FILTER_FREQUENCY_WINDOW_RECTANGULAR)
    {
        return (1.0f);
    }
    if (index == 0 || index == order)
    {
        return (window == FILTER_FREQUENCY_WINDOW_HAMMING ? 0.08f : 0.0f);
    }

    float cosine = cosf((2.0f * PI) * ((float) index / order));
    switch (window)
    {
    case FILTER_FREQUENCY_WINDOW_HAMMING:
        return (0.54f - 0.46f * cosine);
    case FILTER_FREQUENCY_WINDOW_HANN:
        return (0.5f - 0.5f * cosine);
    case FILTER_FREQUENCY_WINDOW_BLACKMAN:
        return (0.42f - 0.5f * cosine + 0.08f * (2.0f * cosine * cosine - 1.0f));
    default:
        return (0.0f);
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/

static float Filter_Frequency_Calculate_Coefficient(const Struct_Filter_Frequency *self, uint32_t index, Enum_Filter_Frequency_Type type, float omega_low,
                                                    float omega_high, Enum_Filter_Frequency_Window window);

/**
 * @brief 初始化线性相位 FIR 滤波器系数并按通带参考频率归一化。
 * @details 利用对称性 \f$\tilde{h}[n] = \tilde{h}[M - n]\f$，仅遍历 \f$i = 0, \dots, \lfloor M/2 \rfloor\f$ 计算参考增益
 * \f[
 * G(\omega_{\mathrm{ref}}) = \sum_{n=0}^{M} \tilde{h}[n]\cos\!\left(\left(n - \frac{M}{2}\right)\omega_{\mathrm{ref}}\right),
 * \qquad h[i] = h[M - i] = \frac{\tilde{h}[i]}{G(\omega_{\mathrm{ref}})}
 * \f]
 * 其中低通/带阻取 \f$\omega_{\mathrm{ref}} = 0\f$，高通取 \f$\omega_{\mathrm{ref}} = \pi\f$，带通取 \f$\omega_{\mathrm{ref}} = \frac{\omega_L + \omega_H}{2}\f$。
 */
bool Filter_Frequency_Init(Struct_Filter_Frequency *self, float value_constrain_low, float value_constrain_high, Enum_Filter_Frequency_Type filter_frequency_type, float frequency_low, float frequency_high, float sampling_frequency, Enum_Filter_Frequency_Window window)
{
    if (!self || !self->System_Function || !self->Input_Signal || self->Order == 0 || self->Order == UINT32_MAX ||
        Basic_Math_Is_Invalid_Float(value_constrain_low) ||
        Basic_Math_Is_Invalid_Float(value_constrain_high) ||
        Basic_Math_Is_Invalid_Float(frequency_low) ||
        Basic_Math_Is_Invalid_Float(frequency_high) ||
        Basic_Math_Is_Invalid_Float(sampling_frequency) ||
        value_constrain_low > value_constrain_high || sampling_frequency <= 0.0f ||
        (unsigned) filter_frequency_type > FILTER_FREQUENCY_TYPE_BANDSTOP ||
        (unsigned) window > FILTER_FREQUENCY_WINDOW_BLACKMAN)
    {
        return (false);
    }

    float nyquist = sampling_frequency / 2.0f;
    if ((filter_frequency_type != FILTER_FREQUENCY_TYPE_HIGHPASS &&
         (frequency_low <= 0.0f || frequency_low >= nyquist)) ||
        (filter_frequency_type != FILTER_FREQUENCY_TYPE_LOWPASS &&
         (frequency_high <= 0.0f || frequency_high >= nyquist)) ||
        ((filter_frequency_type == FILTER_FREQUENCY_TYPE_BANDPASS ||
          filter_frequency_type == FILTER_FREQUENCY_TYPE_BANDSTOP) &&
         frequency_low >= frequency_high) ||
        ((filter_frequency_type == FILTER_FREQUENCY_TYPE_HIGHPASS ||
          filter_frequency_type == FILTER_FREQUENCY_TYPE_BANDSTOP) &&
         self->Order % 2 != 0))
    {
        return (false);
    }

    float omega_low = filter_frequency_type == FILTER_FREQUENCY_TYPE_HIGHPASS ? 0.0f : (frequency_low / sampling_frequency) * (2.0f * PI);
    float omega_high = filter_frequency_type == FILTER_FREQUENCY_TYPE_LOWPASS ? 0.0f : (frequency_high / sampling_frequency) * (2.0f * PI);
    float omega_reference = 0.0f;
    if (filter_frequency_type == FILTER_FREQUENCY_TYPE_HIGHPASS)
    {
        omega_reference = PI;
    }
    else if (filter_frequency_type == FILTER_FREQUENCY_TYPE_BANDPASS)
    {
        omega_reference = (omega_low + omega_high) / 2.0f;
    }

    double gain = 0.0;
    float coefficient_max = 0.0f;
    // 先验证整组系数与归一化, 通过后再写入, 不占用阶数相关的临时数组。
    for (uint32_t i = 0; i <= self->Order / 2; i++)
    {
        float coefficient = Filter_Frequency_Calculate_Coefficient(self, i, filter_frequency_type, omega_low, omega_high, window);
        if (Basic_Math_Is_Invalid_Float(coefficient))
        {
            return (false);
        }
        coefficient_max = fmaxf(coefficient_max, fabsf(coefficient));
        float reference = cosf(((float) i - self->Order / 2.0f) * omega_reference);
        gain += (double) coefficient * (double) reference * (i == self->Order - i ? 1.0 : 2.0);
    }

    float normalization = (float) gain;
    if (Basic_Math_Is_Invalid_Float(normalization) || fabsf(normalization) <= FLT_EPSILON)
    {
        return (false);
    }
    float scale = 1.0f / normalization;
    if (Basic_Math_Is_Invalid_Float(coefficient_max * scale))
    {
        return (false);
    }

    for (uint32_t i = 0; i <= self->Order / 2; i++)
    {
        float coefficient = Filter_Frequency_Calculate_Coefficient(self, i, filter_frequency_type, omega_low, omega_high, window) * scale;
        self->System_Function[i] = coefficient;
        self->System_Function[self->Order - i] = coefficient;
    }

    self->Value_Constrain_Low = value_constrain_low;
    self->Value_Constrain_High = value_constrain_high;
    self->Filter_Frequency_Type = filter_frequency_type;
    self->Frequency_Low = frequency_low;
    self->Frequency_High = frequency_high;
    self->Sampling_Frequency = sampling_frequency;
    Filter_Frequency_Reset(self);
    return (true);
}

/**
 * @brief 计算单个未归一化的加窗理想冲激响应系数 \f$\tilde{h}[n] = w[n] \cdot h_{\mathrm{ideal}}[n]\f$。
 * @details 令 \f$\delta_n = n - \frac{M}{2}\f$、\f$\mathrm{sinc}(x) = \frac{\sin x}{x}\f$：
 * \f[
 * h_{\mathrm{ideal}}[n] = \begin{cases}
 * \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L), & \mathrm{Lowpass} \\[6pt]
 * \mathrm{sinc}(\delta_n \pi) - \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H), & \mathrm{Highpass} \\[6pt]
 * \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H) - \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L), & \mathrm{Bandpass} \\[6pt]
 * \mathrm{sinc}(\delta_n \pi) + \dfrac{\omega_L}{\pi}\mathrm{sinc}(\delta_n \omega_L) - \dfrac{\omega_H}{\pi}\mathrm{sinc}(\delta_n \omega_H), & \mathrm{Bandstop}
 * \end{cases}
 * \f]
 */
static float Filter_Frequency_Calculate_Coefficient(const Struct_Filter_Frequency *self, uint32_t index, Enum_Filter_Frequency_Type type, float omega_low,
                                                    float omega_high, Enum_Filter_Frequency_Window window)
{
    float position = (float) index - self->Order / 2.0f;
    float coefficient = 0.0f;
    switch (type)
    {
    case FILTER_FREQUENCY_TYPE_LOWPASS:
        coefficient = omega_low / PI * Basic_Math_Sinc(position * omega_low);
        break;
    case FILTER_FREQUENCY_TYPE_HIGHPASS:
        coefficient = Basic_Math_Sinc(position * PI) - omega_high / PI * Basic_Math_Sinc(position * omega_high);
        break;
    case FILTER_FREQUENCY_TYPE_BANDPASS:
        coefficient = omega_high / PI * Basic_Math_Sinc(position * omega_high) - omega_low / PI * Basic_Math_Sinc(position * omega_low);
        break;
    case FILTER_FREQUENCY_TYPE_BANDSTOP:
        coefficient = Basic_Math_Sinc(position * PI) + omega_low / PI * Basic_Math_Sinc(position * omega_low) - omega_high / PI * Basic_Math_Sinc(position * omega_high);
        break;
    }
    return (coefficient * FILTER_FREQUENCY_WINDOW_Value(window, index, self->Order));
}

void Filter_Frequency_Reset(Struct_Filter_Frequency *self)
{
    for (uint32_t i = 0; i <= self->Order; i++)
    {
        self->Input_Signal[i] = 0.0f;
    }
    self->Signal_Flag = 0;
    self->Out = 0.0f;
}

/**
 * @brief 按环形缓冲区从最旧到最新样本的顺序执行对称 FIR 卷积。
 * @details 因 \f$h[n] = h[M - n]\f$，下式与标准因果卷积等价：
 * \f[
 * y[k] = \sum_{n=0}^{M} h[n] \, x[k - M + n] = \sum_{n=0}^{M} h[n] \, x[k - n]
 * \f]
 */
void Filter_Frequency_Calculate(Struct_Filter_Frequency *self)
{
    self->Out = 0.0f;

    uint32_t coefficient = 0;
    for (uint32_t i = self->Signal_Flag; i <= self->Order; i++)
    {
        self->Out += self->System_Function[coefficient++] * self->Input_Signal[i];
    }
    for (uint32_t i = 0; i < self->Signal_Flag; i++)
    {
        self->Out += self->System_Function[coefficient++] * self->Input_Signal[i];
    }
}

float Filter_Frequency_Get_Out(const Struct_Filter_Frequency *self)
{
    return (self->Out);
}

void Filter_Frequency_Set_Now(Struct_Filter_Frequency *self, float now)
{
    float now_value = now;

    // 输入限幅, 全0为不限制
    if (self->Value_Constrain_Low != 0.0f || self->Value_Constrain_High != 0.0f)
    {
        now_value = Basic_Math_Constrain_f32(now, self->Value_Constrain_Low, self->Value_Constrain_High);
    }

    // 将当前值放入被卷积的信号中
    self->Input_Signal[self->Signal_Flag] = now_value;
    self->Signal_Flag++;

    // 若越界则轮回
    if (self->Signal_Flag == self->Order + 1)
    {
        self->Signal_Flag = 0;
    }
}

void Filter_Frequency_Default_Config(Struct_Filter_Frequency_Config *cfg)
{
    *cfg = (Struct_Filter_Frequency_Config){
        .Value_Constrain_High = 1.0f,
        .Type = FILTER_FREQUENCY_TYPE_LOWPASS,
        .Frequency_High = FREQUENCY_FILTER_DEFAULT_SAMPLING_FREQUENCY / 2.0f,
        .Sampling_Frequency = FREQUENCY_FILTER_DEFAULT_SAMPLING_FREQUENCY,
        .Window = FILTER_FREQUENCY_WINDOW_RECTANGULAR};
}
