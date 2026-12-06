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

bool Filter_One_Euro_Init(Struct_Filter_One_Euro *self, float min_cutoff_frequency, float beta,
                          float derivative_cutoff_frequency, float d_t);
void Filter_One_Euro_Reset(Struct_Filter_One_Euro *self, float value);
float Filter_One_Euro_Get_Out(const Struct_Filter_One_Euro *self);
bool Filter_One_Euro_Get_Initialized_Flag(const Struct_Filter_One_Euro *self);
void Filter_One_Euro_Set_Now(Struct_Filter_One_Euro *self, float now);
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
