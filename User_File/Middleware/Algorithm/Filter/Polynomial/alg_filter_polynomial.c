/**
 * @file alg_filter_polynomial.c
 * @author zzm
 * @brief 固定周期标量多项式滤波与微分
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_polynomial.h"
#include "alg_basic.h"
#include <float.h>
#include <string.h>

/**
 * @brief 生成窗口末端的等权最小二乘系数, 成功后清空历史
 * @details 在对称网格 \f$u_i = i - h\f$（\f$h = \frac{N-1}{2}\f$，\f$i = 0, \dots, N-1\f$）上构造
 * 离散正交基 \f$\phi_0(u)=1\f$、\f$\phi_1(u)=u\f$、\f$\phi_2(u)=u^2-\mu_2\f$、
 * \f$\phi_3(u)=u^3-\gamma_3 u\f$，并以双精度计算右端点 \f$u = h\f$ 处的 \f$d\f$ 阶导数权重：
 * \f[
 * c_{d,i} = \frac{1}{\Delta t^d} \sum_{m=d}^{p} \frac{\phi_m^{(d)}(h)\,\phi_m(u_i)}{S_m},
 * \qquad d = 0, \dots, p
 * \f]
 * 其中 \f$\mu_2 = \frac{N^2-1}{12}\f$、\f$\gamma_3 = \frac{3N^2-7}{20}\f$，各基范数平方为
 * \f$S_0 = N\f$、\f$S_1 = \frac{N(N^2-1)}{12}\f$、\f$S_2 = \frac{N(N^2-1)(N^2-4)}{180}\f$、
 * \f$S_3 = \frac{N(N^2-1)(N^2-4)(N^2-9)}{2800}\f$。
 * @param window_size 样本数, 大于拟合阶数且不超过33
 * @param d_t 采样周期, 单位s, 正常有限正数
 * @param polynomial_order 拟合阶数, 0~3
 * @return 参数及有效导数系数可由float表示时为true; 失败保留原状态
 */
bool Filter_Polynomial_Init(Struct_Filter_Polynomial *self, uint32_t window_size, float d_t,
                            uint32_t polynomial_order)
{
    if (polynomial_order > 3 || window_size <= polynomial_order ||
        window_size > FILTER_POLYNOMIAL_MAX_WINDOW_SIZE || Basic_Math_Is_Invalid_Float(d_t) || d_t <= 0.0f)
    {
        return (false);
    }

    float coefficient[4][FILTER_POLYNOMIAL_MAX_WINDOW_SIZE] = {0};
    float coefficient_max[4] = {0};
    double n = window_size;
    double half = (n - 1.0) / 2.0;
    double n_squared = n * n;
    double norm_1 = n * (n_squared - 1.0) / 12.0;
    double mean_2 = (n_squared - 1.0) / 12.0;
    double norm_2 = n * (n_squared - 1.0) * (n_squared - 4.0) / 180.0;
    double projection_3 = (3.0 * n_squared - 7.0) / 20.0;
    double norm_3 = n * (n_squared - 1.0) * (n_squared - 4.0) * (n_squared - 9.0) / 2800.0;
    double sampling_frequency = 1.0 / (double) d_t;

    for (uint32_t i = 0; i < window_size; i++)
    {
        // 对称采样坐标上的离散正交基, 在窗口末端half处求值及求导。
        double u = (double) i - half;
        double value[4] = {1.0 / n, 0.0, 0.0, 0.0};
        if (polynomial_order >= 1)
        {
            double basis = u / norm_1;
            value[0] += half * basis;
            value[1] += basis;
        }
        if (polynomial_order >= 2)
        {
            double basis = (u * u - mean_2) / norm_2;
            value[0] += (half * half - mean_2) * basis;
            value[1] += 2.0 * half * basis;
            value[2] += 2.0 * basis;
        }
        if (polynomial_order >= 3)
        {
            double basis = (u * u * u - projection_3 * u) / norm_3;
            value[0] += (half * half * half - projection_3 * half) * basis;
            value[1] += (3.0 * half * half - projection_3) * basis;
            value[2] += 6.0 * half * basis;
            value[3] += 6.0 * basis;
        }

        double scale = 1.0;
        for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
        {
            double scaled = value[derivative] * scale;
            if (fabs(scaled) > (double) FLT_MAX)
            {
                return (false);
            }
            float result = (float) scaled;
            if (Basic_Math_Is_Invalid_Float(result))
            {
                return (false);
            }
            coefficient[derivative][i] = result;
            if (fabsf(result) > coefficient_max[derivative])
            {
                coefficient_max[derivative] = fabsf(result);
            }
            scale *= sampling_frequency;
        }
    }

    for (uint32_t derivative = 0; derivative <= polynomial_order; derivative++)
    {
        if (coefficient_max[derivative] == 0.0f)
        {
            return (false);
        }
    }

    memcpy(self->Coefficient, coefficient, sizeof(self->Coefficient));
    self->Window_Size = window_size;
    self->Polynomial_Order = polynomial_order;
    Filter_Polynomial_Reset(self, 0.0f);
    return (true);
}

/**
 * @brief 清空窗口计数, 原量对齐到给定值, 导数清零; 不创建虚构历史样本
 */
void Filter_Polynomial_Reset(Struct_Filter_Polynomial *self, float value)
{
    self->Now = value;
    self->Out[0] = value;
    self->Out[1] = 0.0f;
    self->Out[2] = 0.0f;
    self->Out[3] = 0.0f;
    self->Signal_Flag = 0;
    self->Sample_Count = 0;
}

/**
 * @brief 推进滑动窗口并计算最新时刻的多项式平滑值及 \f$1 \sim p\f$ 阶时间导数。
 * @details 窗口满载后，按从最旧到最新的顺序以当前样本 \f$x[k]\f$ 作基准差分乘加：
 * \f[
 * \begin{aligned}
 * y^{(0)}[k] &= x[k] + \sum_{i=0}^{N-1} c_{0,i} \bigl(x[k - N + 1 + i] - x[k]\bigr) \\
 * y^{(d)}[k] &= \sum_{i=0}^{N-1} c_{d,i} \bigl(x[k - N + 1 + i] - x[k]\bigr), \qquad d = 1, \dots, p
 * \end{aligned}
 * \f]
 */
void Filter_Polynomial_TIM_Calculate_PeriodElapsedCallback(Struct_Filter_Polynomial *self)
{
    if (self->Window_Size == 0)
    {
        return;
    }

    self->Input_Signal[self->Signal_Flag] = self->Now;
    self->Signal_Flag++;
    if (self->Signal_Flag == self->Window_Size)
    {
        self->Signal_Flag = 0;
    }
    if (self->Sample_Count < self->Window_Size)
    {
        self->Sample_Count++;
    }

    self->Out[0] = self->Now;
    self->Out[1] = 0.0f;
    self->Out[2] = 0.0f;
    self->Out[3] = 0.0f;
    if (self->Sample_Count < self->Window_Size)
    {
        return;
    }

    uint32_t coefficient = 0;
    for (uint32_t i = self->Signal_Flag; i < self->Window_Size; i++)
    {
        float difference = self->Input_Signal[i] - self->Now;
        for (uint32_t derivative = 0; derivative <= self->Polynomial_Order; derivative++)
        {
            self->Out[derivative] += self->Coefficient[derivative][coefficient] * difference;
        }
        coefficient++;
    }
    for (uint32_t i = 0; i < self->Signal_Flag; i++)
    {
        float difference = self->Input_Signal[i] - self->Now;
        for (uint32_t derivative = 0; derivative <= self->Polynomial_Order; derivative++)
        {
            self->Out[derivative] += self->Coefficient[derivative][coefficient] * difference;
        }
        coefficient++;
    }
}

void Filter_Polynomial_Default_Config(Struct_Filter_Polynomial_Config *config)
{
    *config = (Struct_Filter_Polynomial_Config){
        .Window_Size = 0,
        .D_T = 0.001f,
        .Polynomial_Order = 2,
    };
}

void Filter_Polynomial_Set_Now(Struct_Filter_Polynomial *self, float now)
{
    self->Now = now;
}

float Filter_Polynomial_Get_Out(const Struct_Filter_Polynomial *self)
{
    return (self->Out[0]);
}

float Filter_Polynomial_Get_First_Derivative(const Struct_Filter_Polynomial *self)
{
    return (self->Out[1]);
}

float Filter_Polynomial_Get_Second_Derivative(const Struct_Filter_Polynomial *self)
{
    return (self->Out[2]);
}

float Filter_Polynomial_Get_Third_Derivative(const Struct_Filter_Polynomial *self)
{
    return (self->Out[3]);
}

uint32_t Filter_Polynomial_Get_Polynomial_Order(const Struct_Filter_Polynomial *self)
{
    return (self->Polynomial_Order);
}

bool Filter_Polynomial_Get_Ready_Flag(const Struct_Filter_Polynomial *self)
{
    return (self->Window_Size != 0 && self->Sample_Count == self->Window_Size);
}
