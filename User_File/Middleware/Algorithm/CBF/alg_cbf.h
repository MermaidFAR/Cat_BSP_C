/**
 * @file alg_cbf.h
 * @brief 定长控制屏障函数安全滤波器，包含标量解析投影与多约束软松弛 QP。
 */

#ifndef ALG_CBF_H
#define ALG_CBF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define CBF_QP_MAX_CONTROL_DIM 4
#define CBF_QP_MAX_CONSTRAINTS 8
#define CBF_QP_MAX_ITERATIONS 64U

typedef enum Enum_CBF_Scalar_Mode
{
    CBF_SCALAR_UNINITIALIZED,
    CBF_SCALAR_FIRST_ORDER,
    CBF_SCALAR_SECOND_ORDER
} Enum_CBF_Scalar_Mode;

/**
 * @brief 将名义指令投影到状态屏障与执行器限幅的交集。
 * @details 一阶模型为 x' = drift_f0 + b0*u，二阶模型为 x' = v、v' = drift_f0 + b0*u。
 * x、v 的单位分别为 U、U/s，alpha、alpha1、alpha2 的单位为 1/s。
 * 一阶 drift_f0、b0*u 的单位为 U/s，二阶为 U/s²。u 必须与执行器硬限幅同量纲。
 * 先核对模型增益方向和硬限幅，再从较小的正 alpha 开始调节接近边界的速度。
 * 二阶在连续模型下还要求初始状态满足两个高阶屏障的速度条件；控制周期、模型误差
 * 和可用制动能力都会影响安全裕量。约束无交集时输出最大可用纠偏量并返回 false。
 */
typedef struct Struct_CBF_Scalar
{
    Enum_CBF_Scalar_Mode Mode;
    float X_Min;
    float X_Max;
    float U_Min;
    float U_Max;
    float Rate;
    float Stiffness;
    float Input_Gain;
    float Out;
    bool Active;
} Struct_CBF_Scalar;

typedef struct Struct_CBF_Constraint
{
    float Normal[CBF_QP_MAX_CONTROL_DIM];
    float Bound;
} Struct_CBF_Constraint;

/**
 * @brief 在输入盒内求解带软屏障约束的最小改变量。
 * 首次 Init 前以 {0} 初始化实例，运行维度可在再次成功配置时改变。
 * @details 每行用独立的非负松弛量 δ_i 放宽为 a_iᵀu + δ_i ≥ b_i。
 * 代价为 ||u-u_nom||²/2 + slack_weight*||δ||²/2。
 * 建议先归一化输入和约束行，再从 slack_weight=1000 开始调节。
 * 较大的权重减小软约束违例，同时可能增加达到容差所需的迭代数。
 * 对偶加速投影梯度使用 u=clip(u_nom+Aᵀλ)、δ=λ/slack_weight。收尾用小维度
 * Newton 步修正活动约束，尤其适合输入已贴住限幅的情形。硬输入盒始终生效。
 * CBF_QP_Solve 返回 true 表示得到有限的盒内输出；用 CBF_QP_Is_Converged 判断求解精度。
 * 软约束即使收敛也可能有违例；安全裕量由应用层决定。
 */
typedef struct Struct_CBF_QP
{
    Struct_CBF_Constraint Rows[CBF_QP_MAX_CONSTRAINTS];
    float U_Min[CBF_QP_MAX_CONTROL_DIM];
    float U_Max[CBF_QP_MAX_CONTROL_DIM];
    float Out[CBF_QP_MAX_CONTROL_DIM];
    float Inverse_Weight;
    float Tolerance;
    uint32_t Iteration_Limit;
    uint8_t Count;
    uint8_t Control_Dim;
    uint8_t Max_Constraints;
    bool Initialized;
    bool Active;
    bool Converged;
} Struct_CBF_QP;

typedef struct Struct_CBF_QP_Config
{
    float Slack_Weight;
    uint32_t Max_Iterations;
    float Tolerance;
} Struct_CBF_QP_Config;

void CBF_QP_Default_Config(Struct_CBF_QP_Config *cfg);
bool CBF_Scalar_Init_First_Order(Struct_CBF_Scalar *self, float x_min, float x_max, float alpha, float b0,
                                 float u_min, float u_max);
bool CBF_Scalar_Init_Second_Order(Struct_CBF_Scalar *self, float x_min, float x_max, float alpha1, float alpha2,
                                  float b0, float u_min, float u_max);
bool CBF_Scalar_Set_State_Bounds(Struct_CBF_Scalar *self, float x_min, float x_max);
bool CBF_Scalar_Set_Input_Bounds(Struct_CBF_Scalar *self, float u_min, float u_max);
bool CBF_Scalar_Filter_First_Order(Struct_CBF_Scalar *self, float u_nom, float x, float drift_f0);
bool CBF_Scalar_Filter_Second_Order(Struct_CBF_Scalar *self, float u_nom, float x, float v, float drift_f0);
float CBF_Scalar_Get_Out(const Struct_CBF_Scalar *self);
bool CBF_Scalar_Is_Active(const Struct_CBF_Scalar *self);
bool CBF_Scalar_Is_Initialized(const Struct_CBF_Scalar *self);
bool CBF_QP_Init(Struct_CBF_QP *self, uint8_t control_dim, uint8_t max_constraints, const float *u_min, const float *u_max, float slack_weight,
                 uint32_t max_iterations, float tolerance);
void CBF_QP_Clear_Constraints(Struct_CBF_QP *self);
bool CBF_QP_Add_Constraint(Struct_CBF_QP *self, const float *a, float b);
bool CBF_QP_Solve(Struct_CBF_QP *self, const float *u_nom);
const float *CBF_QP_Get_Out(const Struct_CBF_QP *self);
bool CBF_QP_Is_Active(const Struct_CBF_QP *self);
bool CBF_QP_Is_Converged(const Struct_CBF_QP *self);

#ifdef __cplusplus
}
#endif

#endif
