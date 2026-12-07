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
 *
 * 设窗口长度为 \f$N\f$（\f$p < N \le 33\f$）、拟合阶数为 \f$p \in \{0, 1, 2, 3\}\f$、采样周期为 \f$\Delta t\f$。
 * 定义对称离散坐标 \f$h = \frac{N - 1}{2}\f$ 与 \f$u_i = i - h\f$（\f$i = 0, \dots, N-1\f$），
 * 最小二乘拟合多项式 \f$P(u) = \sum_{m=0}^{p} a_m \phi_m(u)\f$ 最小化
 * \f$\sum_{i=0}^{N-1}\bigl(P(u_i) - x[k - N + 1 + i]\bigr)^2\f$，其中离散正交基为：
 * \f[
 * \begin{aligned}
 * \phi_0(u) &= 1, & S_0 &= N \\
 * \phi_1(u) &= u, & S_1 &= \frac{N(N^2 - 1)}{12} \\
 * \phi_2(u) &= u^2 - \mu_2, & \mu_2 &= \frac{N^2 - 1}{12}, \quad S_2 = \frac{N(N^2 - 1)(N^2 - 4)}{180} \\
 * \phi_3(u) &= u^3 - \gamma_3 u, & \gamma_3 &= \frac{3N^2 - 7}{20}, \quad S_3 = \frac{N(N^2 - 1)(N^2 - 4)(N^2 - 9)}{2800}
 * \end{aligned}
 * \f]
 * 在窗口右端点 \f$u = h\f$ 求值及求导得到的 \f$d\f$ 阶导数 FIR 系数（\f$d = 0, \dots, p\f$）为：
 * \f[
 * c_{d,i} = \frac{1}{\Delta t^d} \sum_{m=d}^{p} \frac{\phi_m^{(d)}(h) \, \phi_m(u_i)}{S_m}
 * \f]
 * 窗口填满后利用 \f$\sum_{i=0}^{N-1} c_{0,i} = 1\f$ 与 \f$\sum_{i=0}^{N-1} c_{d,i} = 0\f$（\f$d \ge 1\f$），
 * 以当前样本 \f$x[k]\f$ 为基准作差分乘加以抑制浮点抵消误差：
 * \f[
 * \begin{aligned}
 * y^{(0)}[k] &= x[k] + \sum_{i=0}^{N-1} c_{0,i} \bigl(x[k - N + 1 + i] - x[k]\bigr) \\
 * y^{(d)}[k] &= \sum_{i=0}^{N-1} c_{d,i} \bigl(x[k - N + 1 + i] - x[k]\bigr), \qquad d = 1, \dots, p
 * \end{aligned}
 * \f]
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

/**
 * @brief 通过对称离散正交多项式基 \f$\{\phi_m\}_{m=0}^{p}\f$ 离线生成右端点 \f$u = \frac{N-1}{2}\f$
 *        处的 \f$0 \sim p\f$ 阶导数等权最小二乘 FIR 系数 \f$c_{d,i}\f$。
 */
bool Filter_Polynomial_Init(Struct_Filter_Polynomial *self, uint32_t window_size, float d_t,
                            uint32_t polynomial_order);
void Filter_Polynomial_Reset(Struct_Filter_Polynomial *self, float value);
void Filter_Polynomial_Set_Now(Struct_Filter_Polynomial *self, float now);

/**
 * @brief 将当前样本写入窗口；收满 \f$N\f$ 个样本后以 \f$x[k - N + 1 + i] - x[k]\f$ 差分形式计算
 *        \f$y^{(0)}[k]\f$ 及 \f$y^{(d)}[k]\f$（\f$1 \le d \le p\f$）。
 */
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
