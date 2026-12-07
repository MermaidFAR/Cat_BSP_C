#include "alg_cbf.h"
#include "alg_basic.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(Struct_CBF_QP) < 300, "CBF QP instance exceeds its storage budget");

void CBF_QP_Default_Config(Struct_CBF_QP_Config *cfg)
{
    *cfg = (Struct_CBF_QP_Config){1000.0f, 24U, 1e-3f};
}

static bool CBF_Vector_Is_Finite(const float *vector, uint8_t dimension)
{
    if (!vector)
        return false;
    for (uint8_t i = 0; i < dimension; ++i)
    {
        if (!isfinite(vector[i]))
            return false;
    }
    return true;
}

static bool CBF_Scalar_Valid_State_Bounds(float lower, float upper);
static bool CBF_Scalar_Valid_Input_Bounds(float lower, float upper);
static bool CBF_Scalar_Init(Struct_CBF_Scalar *self, Enum_CBF_Scalar_Mode mode, float x_min, float x_max, float rate,
                            float stiffness, float b0, float u_min, float u_max);
static bool CBF_Scalar_Filter(Struct_CBF_Scalar *self, Enum_CBF_Scalar_Mode mode, float nominal, float x, float v, float drift);
static float CBF_QP_Dot(uint8_t dimension, const float *left, const float *right);
static bool CBF_QP_Evaluate(const Struct_CBF_QP *self, const float *nominal, const float *dual, float *candidate, float *residual);
static float CBF_QP_Residual(const Struct_CBF_QP *self, const float *dual, const float *residual);
static float CBF_QP_Merit(const Struct_CBF_QP *self, const float *candidate, const float *nominal, float *violation);
static bool CBF_QP_Solve_Direction(uint8_t dimension, float factor[][CBF_QP_MAX_CONTROL_DIM], float *direction);
static bool CBF_QP_Polish(Struct_CBF_QP *self, const float *nominal, float *candidate, uint32_t limit);
static void CBF_QP_Set_Zero_Out(Struct_CBF_QP *self);
static bool CBF_QP_Fail(Struct_CBF_QP *self);

bool CBF_Scalar_Init_First_Order(Struct_CBF_Scalar *self, float x_min, float x_max, float alpha, float b0,
                                 float u_min, float u_max)
{
    return CBF_Scalar_Init(self, CBF_SCALAR_FIRST_ORDER, x_min, x_max, 0.0f, alpha, b0, u_min, u_max);
}

bool CBF_Scalar_Init_Second_Order(Struct_CBF_Scalar *self, float x_min, float x_max, float alpha1, float alpha2,
                                  float b0, float u_min, float u_max)
{
    if (!isfinite(alpha1) || !isfinite(alpha2) || alpha1 <= 0.0f || alpha2 <= 0.0f)
    {
        return false;
    }
    return CBF_Scalar_Init(self, CBF_SCALAR_SECOND_ORDER, x_min, x_max, alpha1 + alpha2,
                           alpha1 * alpha2, b0, u_min, u_max);
}

bool CBF_Scalar_Set_State_Bounds(Struct_CBF_Scalar *self, float x_min, float x_max)
{
    if (!CBF_Scalar_Valid_State_Bounds(x_min, x_max))
    {
        return false;
    }
    self->X_Min = x_min;
    self->X_Max = x_max;
    return true;
}

bool CBF_Scalar_Set_Input_Bounds(Struct_CBF_Scalar *self, float u_min, float u_max)
{
    if (!CBF_Scalar_Valid_Input_Bounds(u_min, u_max))
    {
        return false;
    }
    self->U_Min = u_min;
    self->U_Max = u_max;
    self->Out = Basic_Math_Constrain_f32(self->Out, self->U_Min, self->U_Max);
    return true;
}

bool CBF_Scalar_Filter_First_Order(Struct_CBF_Scalar *self, float u_nom, float x, float drift_f0)
{
    return CBF_Scalar_Filter(self, CBF_SCALAR_FIRST_ORDER, u_nom, x, 0.0f, drift_f0);
}

bool CBF_Scalar_Filter_Second_Order(Struct_CBF_Scalar *self, float u_nom, float x, float v, float drift_f0)
{
    return CBF_Scalar_Filter(self, CBF_SCALAR_SECOND_ORDER, u_nom, x, v, drift_f0);
}

float CBF_Scalar_Get_Out(const Struct_CBF_Scalar *self)
{
    return self->Out;
}

bool CBF_Scalar_Is_Active(const Struct_CBF_Scalar *self)
{
    return self->Active;
}

bool CBF_Scalar_Is_Initialized(const Struct_CBF_Scalar *self)
{
    return self->Mode != CBF_SCALAR_UNINITIALIZED;
}

static bool CBF_Scalar_Valid_State_Bounds(float lower, float upper)
{
    return isfinite(lower) && isfinite(upper) && lower < upper;
}

static bool CBF_Scalar_Valid_Input_Bounds(float lower, float upper)
{
    return isfinite(lower) && isfinite(upper) && lower <= upper;
}

static bool CBF_Scalar_Init(Struct_CBF_Scalar *self, Enum_CBF_Scalar_Mode mode, float x_min, float x_max, float rate,
                            float stiffness, float b0, float u_min, float u_max)
{
    if (!CBF_Scalar_Valid_State_Bounds(x_min, x_max) || !CBF_Scalar_Valid_Input_Bounds(u_min, u_max) ||
        !isfinite(rate) || !isfinite(stiffness) || stiffness <= 0.0f ||
        !isfinite(b0) || b0 == 0.0f)
    {
        return false;
    }
    self->X_Min = x_min;
    self->X_Max = x_max;
    self->U_Min = u_min;
    self->U_Max = u_max;
    self->Rate = rate;
    self->Stiffness = stiffness;
    self->Input_Gain = b0;
    self->Mode = mode;
    self->Out = Basic_Math_Constrain_f32(0.0f, self->U_Min, self->U_Max);
    self->Active = false;
    return true;
}

/**
 * @brief 标量一阶/二阶 CBF 统一解析投影。
 * @details 令 \f$ c = -r v - f_0 \f$，由双侧屏障解出安全区间端点
 * \f$ u_1 = (s(x_{\min} - x) + c) / b_0 \f$、\f$ u_2 = (s(x_{\max} - x) + c) / b_0 \f$，
 * 按 \f$ \operatorname{sgn}(b_0) \f$ 确定 \f$ [u_{\mathrm{safe,min}}, u_{\mathrm{safe,max}}] \f$ 后与执行器限幅求交：
 * \f[
 * \begin{aligned}
 * u_L &= \max(u_{\mathrm{safe,min}}, u_{\min}), \qquad u_U = \min(u_{\mathrm{safe,max}}, u_{\max}) \\
 * u &=
 * \begin{cases}
 * \operatorname{clip}(u_{\mathrm{nom}}, u_L, u_U), & u_L \le u_U \\
 * u_{\min}, & u_L > u_U \land u_{\mathrm{safe,max}} < u_{\min} \\
 * u_{\max}, & u_L > u_U \land u_{\mathrm{safe,max}} \ge u_{\min}
 * \end{cases}
 * \end{aligned}
 * \f]
 */
static bool CBF_Scalar_Filter(Struct_CBF_Scalar *self, Enum_CBF_Scalar_Mode mode, float nominal, float x, float v, float drift)
{
    if (self->Mode != mode || !isfinite(nominal) || !isfinite(x) || !isfinite(v) || !isfinite(drift))
    {
        self->Out = Basic_Math_Constrain_f32(0.0f, self->U_Min, self->U_Max);
        self->Active = true;
        return false;
    }

    // 对离上下界的距离 h，一阶用 h' + alpha*h >= 0，二阶用 h'' + self->Rate*h' + self->Stiffness*h >= 0。
    const float offset = -self->Rate * v - drift;
    const float from_lower = (self->Stiffness * (self->X_Min - x) + offset) / self->Input_Gain;
    const float from_upper = (self->Stiffness * (self->X_Max - x) + offset) / self->Input_Gain;
    if (isnan(from_lower) || isnan(from_upper))
    {
        self->Out = Basic_Math_Constrain_f32(0.0f, self->U_Min, self->U_Max);
        self->Active = true;
        return false;
    }

    // 除以负输入增益会反转不等式方向，因此交换计算结果的上下界角色。
    const float safe_lower = self->Input_Gain > 0.0f ? from_lower : from_upper;
    const float safe_upper = self->Input_Gain > 0.0f ? from_upper : from_lower;
    const float lower = fmaxf(safe_lower, self->U_Min);
    const float upper = fminf(safe_upper, self->U_Max);
    if (lower > upper)
    {
        self->Out = safe_upper < self->U_Min ? self->U_Min : self->U_Max;
        self->Active = true;
        return false;
    }
    self->Out = Basic_Math_Constrain_f32(nominal, lower, upper);
    self->Active = self->Out != nominal;
    return true;
}

bool CBF_QP_Init(Struct_CBF_QP *self, uint8_t control_dim, uint8_t max_constraints, const float *u_min, const float *u_max, float slack_weight,
                 uint32_t max_iterations, float tolerance)
{
    if (!self)
        return false;
    if (control_dim == 0 || control_dim > CBF_QP_MAX_CONTROL_DIM ||
        max_constraints == 0 || max_constraints > CBF_QP_MAX_CONSTRAINTS)
    {
        return CBF_QP_Fail(self);
    }
    if (!CBF_Vector_Is_Finite(u_min, control_dim) || !CBF_Vector_Is_Finite(u_max, control_dim) || !isfinite(slack_weight) ||
        slack_weight <= 0.0f || !isfinite(tolerance) || tolerance <= 0.0f ||
        max_iterations == 0U || max_iterations > CBF_QP_MAX_ITERATIONS)
    {
        return CBF_QP_Fail(self);
    }
    for (int i = 0; i < control_dim; ++i)
    {
        if (u_min[i] > u_max[i])
        {
            return CBF_QP_Fail(self);
        }
    }
    const float inverse_weight = 1.0f / slack_weight;
    if (!isfinite(inverse_weight) || inverse_weight <= 0.0f)
    {
        return CBF_QP_Fail(self);
    }
    self->Control_Dim = control_dim;
    self->Max_Constraints = max_constraints;
    memmove(self->U_Min, u_min, self->Control_Dim * sizeof(float));
    memmove(self->U_Max, u_max, self->Control_Dim * sizeof(float));
    self->Inverse_Weight = inverse_weight;
    self->Iteration_Limit = max_iterations;
    self->Tolerance = tolerance;
    self->Initialized = true;
    CBF_QP_Clear_Constraints(self);
    CBF_QP_Set_Zero_Out(self);
    self->Active = false;
    return true;
}

void CBF_QP_Clear_Constraints(Struct_CBF_QP *self)
{
    self->Count = 0;
    self->Converged = false;
}

bool CBF_QP_Add_Constraint(Struct_CBF_QP *self, const float *a, float b)
{
    if (!self->Initialized || self->Count == self->Max_Constraints || !CBF_Vector_Is_Finite(a, self->Control_Dim) || !isfinite(b))
    {
        return CBF_QP_Fail(self);
    }
    memmove(self->Rows[self->Count].Normal, a, self->Control_Dim * sizeof(float));
    self->Rows[self->Count].Bound = b;
    ++self->Count;
    self->Converged = false;
    return true;
}

/**
 * @brief 采用 Nesterov 加速对偶投影梯度与活动集投影牛顿收尾求解软松弛 CBF-QP。
 * @details 取对偶梯度 Lipschitz 常数 Gershgorin 上界 \f$ L = \max_i \left(w^{-1} + \sum_{j=1}^{m} |\mathbf{a}_i^\top \mathbf{a}_j|\right) \f$
 * 与步长 \f$ \eta = 1 / L \f$，第 \f$ k \f$ 步对偶更新为：
 * \f[
 * \begin{aligned}
 * \boldsymbol{\lambda}^{(k+1)} &= \max\!\left(\mathbf{0},\; \mathbf{y}^{(k)} + \eta\,\mathbf{r}(\mathbf{y}^{(k)})\right) \\
 * \mathbf{y}^{(k+1)} &= \boldsymbol{\lambda}^{(k+1)} + \frac{k}{k + 3}\left(\boldsymbol{\lambda}^{(k+1)} - \boldsymbol{\lambda}^{(k)}\right)
 * \end{aligned}
 * \f]
 * 若在预算内未达容差，则调用原空间活动集牛顿步对候选解继续精修。
 */
bool CBF_QP_Solve(Struct_CBF_QP *self, const float *u_nom)
{
    if (!self->Initialized || !CBF_Vector_Is_Finite(u_nom, self->Control_Dim))
    {
        return CBF_QP_Fail(self);
    }

    self->Converged = false;
    float previous[CBF_QP_MAX_CONSTRAINTS] = {0};
    float dual[CBF_QP_MAX_CONSTRAINTS] = {0};
    float accelerated[CBF_QP_MAX_CONSTRAINTS] = {0};
    float residual[CBF_QP_MAX_CONSTRAINTS];
    float candidate[CBF_QP_MAX_CONTROL_DIM];
    if (!CBF_QP_Evaluate(self, u_nom, dual, candidate, residual))
    {
        return CBF_QP_Fail(self);
    }
    if (CBF_QP_Residual(self, dual, residual) <= self->Tolerance)
    {
        memmove(self->Out, candidate, self->Control_Dim * sizeof(float));
        self->Converged = true;
    }
    else
    {
        // Gershgorin 上界保证步长不超过对偶梯度的 Lipschitz 倒数。
        float lipschitz = 0.0f;
        for (int i = 0; i < self->Count; ++i)
        {
            float row_sum = self->Inverse_Weight;
            for (int j = 0; j < self->Count; ++j)
            {
                row_sum += fabsf(CBF_QP_Dot(self->Control_Dim, self->Rows[i].Normal, self->Rows[j].Normal));
            }
            if (!isfinite(row_sum))
            {
                return CBF_QP_Fail(self);
            }
            lipschitz = fmaxf(lipschitz, row_sum);
        }
        const float step = 1.0f / lipschitz;
        if (!isfinite(step) || step <= 0.0f)
        {
            return CBF_QP_Fail(self);
        }

        const uint32_t polish_limit = self->Iteration_Limit / 4U < 4U ? self->Iteration_Limit / 4U : 4U;
        for (uint32_t iteration = 0; iteration < self->Iteration_Limit - polish_limit; ++iteration)
        {
            if (iteration != 0U && !CBF_QP_Evaluate(self, u_nom, accelerated, candidate, residual))
            {
                return CBF_QP_Fail(self);
            }
            const float momentum = (float) iteration / ((float) iteration + 3.0f);
            for (int i = 0; i < self->Count; ++i)
            {
                const float next = accelerated[i] + step * residual[i];
                if (!isfinite(next))
                {
                    return CBF_QP_Fail(self);
                }
                dual[i] = fmaxf(0.0f, next);
                accelerated[i] = dual[i] + momentum * (dual[i] - previous[i]);
                previous[i] = dual[i];
            }
            if (!CBF_QP_Evaluate(self, u_nom, dual, candidate, residual))
            {
                return CBF_QP_Fail(self);
            }
            if (CBF_QP_Residual(self, dual, residual) <= self->Tolerance)
            {
                self->Converged = true;
                break;
            }
        }
        if (!self->Converged && !CBF_QP_Polish(self, u_nom, candidate, polish_limit))
        {
            return CBF_QP_Fail(self);
        }
        memmove(self->Out, candidate, self->Control_Dim * sizeof(float));
    }

    self->Active = false;
    for (int i = 0; i < self->Control_Dim; ++i)
    {
        self->Active = self->Active || self->Out[i] != u_nom[i];
    }
    return true;
}

const float *CBF_QP_Get_Out(const Struct_CBF_QP *self)
{
    return self->Out;
}

bool CBF_QP_Is_Active(const Struct_CBF_QP *self)
{
    return self->Active;
}

bool CBF_QP_Is_Converged(const Struct_CBF_QP *self)
{
    return self->Converged;
}

static float CBF_QP_Dot(uint8_t dimension, const float *left, const float *right)
{
    float value = 0.0f;
    for (int i = 0; i < dimension; ++i)
    {
        value += left[i] * right[i];
    }
    return value;
}

/**
 * @brief 由对偶变量 \f$ \boldsymbol{\lambda} \f$ 恢复盒内原变量候选解与约束残差。
 * \f[
 * \begin{aligned}
 * \mathbf{u}(\boldsymbol{\lambda}) &= \operatorname{clip}\!\left(\mathbf{u}_{\mathrm{nom}} + \mathbf{A}^\top \boldsymbol{\lambda},\; \mathbf{u}_{\min},\; \mathbf{u}_{\max}\right) \\
 * r_i(\boldsymbol{\lambda}) &= b_i - \mathbf{a}_i^\top \mathbf{u}(\boldsymbol{\lambda}) - w^{-1}\lambda_i, \quad i = 1, \dots, m
 * \end{aligned}
 * \f]
 */
static bool CBF_QP_Evaluate(const Struct_CBF_QP *self, const float *nominal, const float *dual, float *candidate, float *residual)
{
    memmove(candidate, nominal, self->Control_Dim * sizeof(float));
    for (int i = 0; i < self->Count; ++i)
    {
        for (int j = 0; j < self->Control_Dim; ++j)
        {
            candidate[j] += self->Rows[i].Normal[j] * dual[i];
        }
    }
    if (!CBF_Vector_Is_Finite(candidate, self->Control_Dim))
    {
        return false;
    }
    for (int i = 0; i < self->Control_Dim; ++i)
    {
        candidate[i] = Basic_Math_Constrain_f32(candidate[i], self->U_Min[i], self->U_Max[i]);
    }
    for (int i = 0; i < self->Count; ++i)
    {
        residual[i] = self->Rows[i].Bound - CBF_QP_Dot(self->Control_Dim, self->Rows[i].Normal, candidate) - dual[i] * self->Inverse_Weight;
        if (!isfinite(residual[i]))
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 计算互补松弛 KKT 停止残差：
 * \f[
 * \rho(\boldsymbol{\lambda}) = \max_{1 \le i \le m}
 * \begin{cases}
 * |r_i|, & \lambda_i > 0 \\
 * \max(0, r_i), & \lambda_i = 0
 * \end{cases}
 * \f]
 */
static float CBF_QP_Residual(const Struct_CBF_QP *self, const float *dual, const float *residual)
{
    // 对偶变量为正时要求残差趋零，为零时允许非正残差。
    float largest = 0.0f;
    for (int i = 0; i < self->Count; ++i)
    {
        const float value = dual[i] > 0.0f ? fabsf(residual[i]) : residual[i];
        largest = fmaxf(largest, value);
    }
    return largest;
}

/**
 * @brief 计算消去最优松弛 \f$ \delta_i = v_i(\mathbf{u}) \f$ 后的缩放原目标（价值函数）。
 * \f[
 * \Phi(\mathbf{u}) = w^{-1}\|\mathbf{u} - \mathbf{u}_{\mathrm{nom}}\|_2^2 + \sum_{i=1}^{m} v_i(\mathbf{u})^2, \qquad
 * v_i(\mathbf{u}) = \max\!\left(0,\; b_i - \mathbf{a}_i^\top \mathbf{u}\right)
 * \f]
 */
static float CBF_QP_Merit(const Struct_CBF_QP *self, const float *candidate, const float *nominal, float *violation)
{
    float change[CBF_QP_MAX_CONTROL_DIM];
    for (int i = 0; i < self->Control_Dim; ++i)
    {
        change[i] = candidate[i] - nominal[i];
    }
    float merit = self->Inverse_Weight * CBF_QP_Dot(self->Control_Dim, change, change);
    for (int i = 0; i < self->Count; ++i)
    {
        const float gap = self->Rows[i].Bound - CBF_QP_Dot(self->Control_Dim, self->Rows[i].Normal, candidate);
        if (!isfinite(gap))
        {
            return INFINITY;
        }
        violation[i] = fmaxf(0.0f, gap);
        merit += violation[i] * violation[i];
    }
    return merit;
}

static bool CBF_QP_Solve_Direction(uint8_t dimension, float factor[][CBF_QP_MAX_CONTROL_DIM], float *direction)
{
    for (int i = 0; i < dimension; ++i)
    {
        for (int j = 0; j <= i; ++j)
        {
            float value = factor[i][j];
            for (int k = 0; k < j; ++k)
            {
                value -= factor[i][k] * factor[j][k];
            }
            if (i == j && !(value > 0.0f))
            {
                return false;
            }
            factor[i][j] = i == j ? sqrtf(value) : value / factor[j][j];
        }
        for (int j = 0; j < i; ++j)
        {
            direction[i] -= factor[i][j] * direction[j];
        }
        direction[i] /= factor[i][i];
    }
    for (int i = dimension - 1; i >= 0; --i)
    {
        for (int j = i + 1; j < dimension; ++j)
        {
            direction[i] -= factor[j][i] * direction[j];
        }
        direction[i] /= factor[i][i];
    }
    return CBF_Vector_Is_Finite(direction, dimension);
}

/**
 * @brief 在自由变量集 \f$ \mathcal{F} \f$ 上执行投影牛顿精修与回溯线搜索。
 * @details 令负半梯度 \f$ \mathbf{g} = w^{-1}(\mathbf{u}_{\mathrm{nom}} - \mathbf{u}) + \sum_{i=1}^{m} v_i(\mathbf{u})\mathbf{a}_i \f$，
 * 锁定贴界且下降方向朝外的分量，在自由子块上以 Cholesky 分解求解
 * \f[
 * \mathbf{H}_{\mathcal{F}\mathcal{F}}\,\Delta\mathbf{u}_{\mathcal{F}} = \mathbf{g}_{\mathcal{F}}, \qquad
 * \mathbf{H}_{\mathcal{F}\mathcal{F}} = w^{-1}\mathbf{I} + \sum_{v_k(\mathbf{u}) > 0} (\mathbf{a}_k)_{\mathcal{F}}(\mathbf{a}_k)_{\mathcal{F}}^\top
 * \f]
 * 并按步长 \f$ \alpha \in \{1, 2^{-1}, \dots, 2^{-7}\} \f$ 做盒内投影回溯直至 \f$ \Phi(\mathbf{u}_{\mathrm{trial}}) \le \Phi(\mathbf{u}) \f$。
 */
static bool CBF_QP_Polish(Struct_CBF_QP *self, const float *nominal, float *candidate, uint32_t limit)
{
    for (uint32_t iteration = 0; iteration <= limit; ++iteration)
    {
        float violation[CBF_QP_MAX_CONSTRAINTS] = {0};
        const float merit = CBF_QP_Merit(self, candidate, nominal, violation);
        if (!isfinite(merit))
        {
            return false;
        }
        float direction[CBF_QP_MAX_CONTROL_DIM];
        for (int j = 0; j < self->Control_Dim; ++j)
        {
            direction[j] = (nominal[j] - candidate[j]) * self->Inverse_Weight;
        }
        for (int i = 0; i < self->Count; ++i)
        {
            for (int j = 0; j < self->Control_Dim; ++j)
            {
                direction[j] += self->Rows[i].Normal[j] * violation[i];
            }
        }
        if (!CBF_Vector_Is_Finite(direction, self->Control_Dim))
        {
            return false;
        }
        // 贴住输入边界且下降方向朝外的分量固定，Newton 步只更新自由分量。
        bool locked[CBF_QP_MAX_CONTROL_DIM];
        float projected_residual = 0.0f;
        for (int i = 0; i < self->Control_Dim; ++i)
        {
            const float at = candidate[i];
            const float descent = direction[i];
            locked[i] = (at <= self->U_Min[i] && descent <= 0.0f) ||
                        (at >= self->U_Max[i] && descent >= 0.0f);
            projected_residual = fmaxf(projected_residual, locked[i] ? 0.0f : fabsf(descent));
        }
        if (projected_residual <= self->Tolerance * self->Inverse_Weight)
        {
            self->Converged = true;
            return true;
        }
        if (iteration == limit)
        {
            break;
        }

        float factor[CBF_QP_MAX_CONTROL_DIM][CBF_QP_MAX_CONTROL_DIM] = {{0}};
        for (int i = 0; i < self->Control_Dim; ++i)
        {
            if (locked[i])
            {
                factor[i][i] = 1.0f;
                direction[i] = 0.0f;
                continue;
            }
            factor[i][i] = self->Inverse_Weight;
            for (int j = 0; j <= i; ++j)
            {
                if (!locked[j])
                {
                    for (int k = 0; k < self->Count; ++k)
                    {
                        if (violation[k] > 0.0f)
                        {
                            factor[i][j] += self->Rows[k].Normal[i] * self->Rows[k].Normal[j];
                        }
                    }
                }
            }
        }
        for (int i = 0; i < self->Control_Dim; ++i)
        {
            if (!CBF_Vector_Is_Finite(factor[i], self->Control_Dim))
                return false;
        }
        if (!CBF_QP_Solve_Direction(self->Control_Dim, factor, direction))
        {
            break;
        }

        for (float step = 1.0f; step >= 0.0078125f; step *= 0.5f)
        {
            float trial[CBF_QP_MAX_CONTROL_DIM];
            for (int j = 0; j < self->Control_Dim; ++j)
            {
                trial[j] = candidate[j] + direction[j] * step;
            }
            if (!CBF_Vector_Is_Finite(trial, self->Control_Dim))
            {
                return false;
            }
            for (int i = 0; i < self->Control_Dim; ++i)
            {
                trial[i] = Basic_Math_Constrain_f32(trial[i], self->U_Min[i], self->U_Max[i]);
            }
            const float trial_merit = CBF_QP_Merit(self, trial, nominal, violation);
            if (!isfinite(trial_merit))
            {
                return false;
            }
            if (trial_merit <= merit)
            {
                memmove(candidate, trial, self->Control_Dim * sizeof(float));
                break;
            }
        }
    }
    return true;
}

static void CBF_QP_Set_Zero_Out(Struct_CBF_QP *self)
{
    for (int i = 0; i < self->Control_Dim; ++i)
    {
        self->Out[i] = Basic_Math_Constrain_f32(0.0f, self->U_Min[i], self->U_Max[i]);
    }
}

static bool CBF_QP_Fail(Struct_CBF_QP *self)
{
    CBF_QP_Set_Zero_Out(self);
    self->Active = true;
    self->Converged = false;
    return false;
}
