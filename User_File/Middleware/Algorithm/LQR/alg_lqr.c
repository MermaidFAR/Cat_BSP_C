#include "alg_lqr.h"
#include "alg_basic.h"
#include <math.h>
#include <string.h>

static void LQR_Set_Zero_Out(Struct_LQR *self)
{
    for (size_t i = 0; i < self->Control_Dim; ++i)
    {
        self->Out[i] = Basic_Math_Constrain_f32(0.0f, self->U_Min[i], self->U_Max[i]);
    }
}

bool LQR_Set_Gain(Struct_LQR *self, const float *gain)
{
    if (!self || !self->K || !gain || !self->State_Dim || !self->Control_Dim ||
        self->State_Dim > SIZE_MAX / sizeof(float) / self->Control_Dim)
        return false;
    size_t count = self->State_Dim * self->Control_Dim;
    for (size_t i = 0; i < count; ++i)
    {
        if (!isfinite(gain[i]))
            return false;
    }
    memmove(self->K, gain, count * sizeof(float));
    return true;
}

bool LQR_Init(Struct_LQR *self, const float *gain, const float *lower, const float *upper)
{
    if (!self || !self->X_Ref || !self->X_Now || !self->U_Min || !self->U_Max ||
        !self->Out || !lower || !upper)
        return false;
    for (size_t i = 0; i < self->Control_Dim; ++i)
    {
        if (!isfinite(lower[i]) || !isfinite(upper[i]) || lower[i] > upper[i])
            return false;
    }
    if (!LQR_Set_Gain(self, gain))
        return false;
    memmove(self->U_Min, lower, self->Control_Dim * sizeof(float));
    memmove(self->U_Max, upper, self->Control_Dim * sizeof(float));
    memset(self->X_Ref, 0, self->State_Dim * sizeof(float));
    memset(self->X_Now, 0, self->State_Dim * sizeof(float));
    LQR_Set_Zero_Out(self);
    return true;
}

void LQR_Set_Ref(Struct_LQR *self, const float *reference)
{
    memmove(self->X_Ref, reference, self->State_Dim * sizeof(float));
}

void LQR_Set_Now(Struct_LQR *self, const float *state)
{
    memmove(self->X_Now, state, self->State_Dim * sizeof(float));
}

/**
 * @brief 执行全状态线性反馈与逐通道限幅计算。
 * \f[
 * u_i = \operatorname{clip}\!\left(\sum_{j=0}^{n-1} K_{ij}\left(x_{\mathrm{ref},j} - x_{\mathrm{now},j}\right),\; u_{\min,i},\; u_{\max,i}\right), \quad i = 0, \dots, m - 1
 * \f]
 * 若任一通道累加结果为非有限数，则全部输出回退为 \f$ \operatorname{clip}(0, u_{\min,i}, u_{\max,i}) \f$ 并返回 false。
 */
bool LQR_TIM_Calculate_PeriodElapsedCallback(Struct_LQR *self)
{
    for (size_t i = 0; i < self->Control_Dim; ++i)
    {
        float sum = 0.0f;
        for (size_t j = 0; j < self->State_Dim; ++j)
        {
            sum += self->K[i * self->State_Dim + j] * (self->X_Ref[j] - self->X_Now[j]);
        }
        if (!isfinite(sum))
        {
            LQR_Set_Zero_Out(self);
            return false;
        }
        self->Out[i] = Basic_Math_Constrain_f32(sum, self->U_Min[i], self->U_Max[i]);
    }
    return true;
}

const float *LQR_Get_Out(const Struct_LQR *self)
{
    return self->Out;
}
