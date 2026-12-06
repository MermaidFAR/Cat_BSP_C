/**
 * @file alg_complex.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 复数计算相关支持库
 * @version 0.1
 * @date 2025-08-22 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef ALG_COMPLEX_H
#define ALG_COMPLEX_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "alg_basic.h"

#ifdef __cplusplus
extern "C" {
#endif
typedef struct Struct_Complex_f32
{
    float Real;
    float Imaginary;
} Struct_Complex_f32;
typedef struct Struct_Mat2_f32
{
    float Data[4];
} Struct_Mat2_f32;

Struct_Complex_f32 Complex_Create(float real, float imaginary);

Struct_Complex_f32 Complex_Zero(void);

Struct_Complex_f32 Complex_Unit_Real(void);

/* Initialize the unit value used by the original default constructor. */
void Complex_Default(Struct_Complex_f32 *self);

Struct_Complex_f32 Complex_Unit_Imaginary(void);

Struct_Complex_f32 Complex_Angle_Unit(float angle);

Struct_Complex_f32 Complex_Polar(float modulus, float angle);

Struct_Complex_f32 Complex_Add(Struct_Complex_f32 a, Struct_Complex_f32 b);

Struct_Complex_f32 Complex_Sub(Struct_Complex_f32 a, Struct_Complex_f32 b);

Struct_Complex_f32 Complex_Scale(Struct_Complex_f32 a, float scale);

Struct_Complex_f32 Complex_Mul(Struct_Complex_f32 a, Struct_Complex_f32 b);

Struct_Complex_f32 Complex_Conjugate(Struct_Complex_f32 a);

float Complex_Norm(Struct_Complex_f32 a);

float Complex_Angle(Struct_Complex_f32 a);

Struct_Complex_f32 Complex_Normalize(Struct_Complex_f32 a);

Struct_Complex_f32 Complex_Inverse(Struct_Complex_f32 a);

Struct_Complex_f32 Complex_Div(Struct_Complex_f32 a, Struct_Complex_f32 b);

Struct_Mat2_f32 Complex_To_Self_Matrix(Struct_Complex_f32 a);

Struct_Mat2_f32 Complex_To_Rotation_Matrix(Struct_Complex_f32 a);

#ifdef __cplusplus
}
#endif

#endif
