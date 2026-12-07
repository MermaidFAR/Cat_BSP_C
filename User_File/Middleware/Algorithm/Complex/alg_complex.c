/**
 * @file alg_complex.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 复数计算相关支持库
 * @version 0.1
 * @date 2025-08-22 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#include "alg_complex.h"

Struct_Complex_f32 Complex_Create(float real, float imaginary)
{
    Struct_Complex_f32 result = {real, imaginary};
    return result;
}

Struct_Complex_f32 Complex_Zero(void)
{
    return Complex_Create(0.0f, 0.0f);
}

Struct_Complex_f32 Complex_Unit_Real(void)
{
    return Complex_Create(1.0f, 0.0f);
}

void Complex_Default(Struct_Complex_f32 *self)
{
    *self = Complex_Unit_Real();
}

Struct_Complex_f32 Complex_Unit_Imaginary(void)
{
    return Complex_Create(0.0f, 1.0f);
}

Struct_Complex_f32 Complex_Angle_Unit(float angle)
{
    return Complex_Create(cosf(angle), sinf(angle));
}

Struct_Complex_f32 Complex_Polar(float modulus, float angle)
{
    return Complex_Create(modulus * cosf(angle), modulus * sinf(angle));
}

Struct_Complex_f32 Complex_Add(Struct_Complex_f32 a, Struct_Complex_f32 b)
{
    return Complex_Create(a.Real + b.Real, a.Imaginary + b.Imaginary);
}

Struct_Complex_f32 Complex_Sub(Struct_Complex_f32 a, Struct_Complex_f32 b)
{
    return Complex_Create(a.Real - b.Real, a.Imaginary - b.Imaginary);
}

Struct_Complex_f32 Complex_Scale(Struct_Complex_f32 a, float scale)
{
    return Complex_Create(a.Real * scale, a.Imaginary * scale);
}

/**
 * @brief 复数乘法：\f$ a b = (a_r b_r - a_i b_i) + \mathrm{i}(a_r b_i + a_i b_r) \f$。
 */
Struct_Complex_f32 Complex_Mul(Struct_Complex_f32 a, Struct_Complex_f32 b)
{
    return Complex_Create(a.Real * b.Real - a.Imaginary * b.Imaginary,
                          a.Real * b.Imaginary + a.Imaginary * b.Real);
}

Struct_Complex_f32 Complex_Conjugate(Struct_Complex_f32 a)
{
    return Complex_Create(a.Real, -a.Imaginary);
}

static float norm_squared(Struct_Complex_f32 a)
{
    return a.Real * a.Real + a.Imaginary * a.Imaginary;
}

/**
 * @brief 计算复数模长 \f$ |z| = \sqrt{a^2 + b^2} \f$。
 */
float Complex_Norm(Struct_Complex_f32 a)
{
    return sqrtf(norm_squared(a));
}

/**
 * @brief 计算复数辐角 \f$ \arg(z) = \operatorname{atan2}(b, a) \f$。
 */
float Complex_Angle(Struct_Complex_f32 a)
{
    return atan2f(a.Imaginary, a.Real);
}

/**
 * @brief 将复数归一化为单位复数 \f$ \hat{z} = z / |z| \f$。
 */
Struct_Complex_f32 Complex_Normalize(Struct_Complex_f32 a)
{
    return Complex_Scale(a, 1.0f / Complex_Norm(a));
}

/**
 * @brief 计算复数倒数；当 \f$ |z|^2 \le \varepsilon \f$ 时返回 \f$ 1 + 0\mathrm{i} \f$，否则返回 \f$ \bar{z} / |z|^2 \f$。
 */
Struct_Complex_f32 Complex_Inverse(Struct_Complex_f32 a)
{
    float squared = norm_squared(a);
    if (squared <= Matrix_Compare_Epsilon)
    {
        return Complex_Unit_Real();
    }
    return Complex_Scale(Complex_Conjugate(a), 1.0f / squared);
}

/**
 * @brief 计算复数除法；当 \f$ |b|^2 \le \varepsilon \f$ 时返回 \f$ a \f$，否则返回 \f$ (a \bar{b}) / |b|^2 \f$。
 */
Struct_Complex_f32 Complex_Div(Struct_Complex_f32 a, Struct_Complex_f32 b)
{
    float squared = norm_squared(b);
    if (squared <= Matrix_Compare_Epsilon)
    {
        return a;
    }
    return Complex_Scale(Complex_Mul(a, Complex_Conjugate(b)), 1.0f / squared);
}

/**
 * @brief 生成复数乘法矩阵：
 * \f[
 * \mathbf{M}(z) =
 * \begin{bmatrix}
 * a & -b \\
 * b & a
 * \end{bmatrix}
 * \f]
 */
Struct_Mat2_f32 Complex_To_Self_Matrix(Struct_Complex_f32 a)
{
    Struct_Mat2_f32 m = {{a.Real, -a.Imaginary, a.Imaginary, a.Real}};
    return m;
}

/**
 * @brief 生成二维旋转矩阵；\f$ |z|^2 \le \varepsilon \f$ 时返回 \f$ \mathbf{I}_2 \f$，否则返回 \f$ \mathbf{M}(z / |z|) \f$。
 */
Struct_Mat2_f32 Complex_To_Rotation_Matrix(Struct_Complex_f32 a)
{
    if (norm_squared(a) <= Matrix_Compare_Epsilon)
    {
        return Complex_To_Self_Matrix(Complex_Unit_Real());
    }
    return Complex_To_Self_Matrix(Complex_Normalize(a));
}
