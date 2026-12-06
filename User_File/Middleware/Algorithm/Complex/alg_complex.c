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

float Complex_Norm(Struct_Complex_f32 a)
{
    return sqrtf(norm_squared(a));
}

float Complex_Angle(Struct_Complex_f32 a)
{
    return atan2f(a.Imaginary, a.Real);
}

Struct_Complex_f32 Complex_Normalize(Struct_Complex_f32 a)
{
    return Complex_Scale(a, 1.0f / Complex_Norm(a));
}

Struct_Complex_f32 Complex_Inverse(Struct_Complex_f32 a)
{
    float squared = norm_squared(a);
    if (squared <= Matrix_Compare_Epsilon)
    {
        return Complex_Unit_Real();
    }
    return Complex_Scale(Complex_Conjugate(a), 1.0f / squared);
}

Struct_Complex_f32 Complex_Div(Struct_Complex_f32 a, Struct_Complex_f32 b)
{
    float squared = norm_squared(b);
    if (squared <= Matrix_Compare_Epsilon)
    {
        return a;
    }
    return Complex_Scale(Complex_Mul(a, Complex_Conjugate(b)), 1.0f / squared);
}

Struct_Mat2_f32 Complex_To_Self_Matrix(Struct_Complex_f32 a)
{
    Struct_Mat2_f32 m = {{a.Real, -a.Imaginary, a.Imaginary, a.Real}};
    return m;
}

Struct_Mat2_f32 Complex_To_Rotation_Matrix(Struct_Complex_f32 a)
{
    if (norm_squared(a) <= Matrix_Compare_Epsilon)
    {
        return Complex_To_Self_Matrix(Complex_Unit_Real());
    }
    return Complex_To_Self_Matrix(Complex_Normalize(a));
}
