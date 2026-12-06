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

float FILTER_FREQUENCY_WINDOW_Value(Enum_Filter_Frequency_Window window,
                                    uint32_t index, uint32_t order);

/**
 * @brief Reusable, Frequency滤波器算法
 * @details Init成功后按固定周期输入有限采样值。Init、Reset与采样不得并发调用。
 * 对称系数的群延迟为阶数/(2*采样率), 更换窗函数不改变同阶群延迟。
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
bool Filter_Frequency_Init(Struct_Filter_Frequency *self, float value_constrain_low, float value_constrain_high, Enum_Filter_Frequency_Type filter_frequency_type, float frequency_low, float frequency_high, float sampling_frequency, Enum_Filter_Frequency_Window window);
void Filter_Frequency_Reset(Struct_Filter_Frequency *self);
void Filter_Frequency_Calculate(Struct_Filter_Frequency *self);
float Filter_Frequency_Get_Out(const Struct_Filter_Frequency *self);
void Filter_Frequency_Set_Now(Struct_Filter_Frequency *self, float now);

#ifdef __cplusplus
}
#endif

#endif
