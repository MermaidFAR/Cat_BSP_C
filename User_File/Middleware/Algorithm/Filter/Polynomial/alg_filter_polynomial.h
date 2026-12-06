/**
 * @file alg_filter_polynomial.h
 * @author zzm
 * @brief 固定周期标量多项式滤波与微分
 */

#ifndef ALG_FILTER_POLYNOMIAL_H
#define ALG_FILTER_POLYNOMIAL_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros -----------------------------------------------------------*/

#define FILTER_POLYNOMIAL_MAX_WINDOW_SIZE 33

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 0~3阶等权滑动多项式滤波器
 * @details 在最新样本时刻求值, 输出原量及其1~3阶时间导数, 单位为U和U/s^n。
 * Init成功后按固定采样周期输入有限值, 每个样本Set_Now后计算一次。
 * 未收满窗口时原量直通、导数为0、Ready为false; 高于拟合阶数的导数恒为0。
 * Ready 表示窗口已填满; 缺测、时间断续或信号坐标重置后应调用 Reset。
 * 调用方负责量纲、角度展开和数值范围, 保证差值及乘加可由float表示。
 * Init、Reset 与采样须单上下文串行调用; 窗口末端求值存在固有相位延迟。
 */
typedef struct Struct_Filter_Polynomial
{
    float Coefficient[4][FILTER_POLYNOMIAL_MAX_WINDOW_SIZE];
    float Input_Signal[FILTER_POLYNOMIAL_MAX_WINDOW_SIZE];
    float Out[4];
    float Now;

    uint32_t Window_Size;
    uint32_t Polynomial_Order;
    uint32_t Signal_Flag;
    uint32_t Sample_Count;
} Struct_Filter_Polynomial;

bool Filter_Polynomial_Init(Struct_Filter_Polynomial *self, uint32_t window_size, float d_t,
                            uint32_t polynomial_order);
void Filter_Polynomial_Reset(Struct_Filter_Polynomial *self, float value);
void Filter_Polynomial_Set_Now(Struct_Filter_Polynomial *self, float now);
void Filter_Polynomial_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Polynomial *self);
float Filter_Polynomial_Get_Out(const Struct_Filter_Polynomial *self);
float Filter_Polynomial_Get_First_Derivative(const Struct_Filter_Polynomial *self);
float Filter_Polynomial_Get_Second_Derivative(const Struct_Filter_Polynomial *self);
float Filter_Polynomial_Get_Third_Derivative(const Struct_Filter_Polynomial *self);
uint32_t Filter_Polynomial_Get_Polynomial_Order(const Struct_Filter_Polynomial *self);
bool Filter_Polynomial_Get_Ready_Flag(const Struct_Filter_Polynomial *self);

typedef struct Struct_Filter_Polynomial_Config
{
    uint32_t Window_Size;
    float D_T;
    uint32_t Polynomial_Order;
} Struct_Filter_Polynomial_Config;

void Filter_Polynomial_Default_Config(Struct_Filter_Polynomial_Config *config);

#ifdef __cplusplus
}
#endif

#endif
