/**
 * @file alg_quaternion.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 四元数计算相关支持库
 * @version 0.1
 * @date 2025-08-22 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef ALG_QUATERNION_H
#define ALG_QUATERNION_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "alg_basic.h"

#ifdef __cplusplus
extern "C" {
#endif
/* 标量在前，Data 顺序为 w、x、y、z。 */
typedef struct Struct_Quaternion_f32
{
    float Data[4];
} Struct_Quaternion_f32;
typedef struct Struct_Vec4_f32
{
    float Data[4];
} Struct_Vec4_f32;
typedef struct Struct_Mat4_f32
{
    float Data[16];
} Struct_Mat4_f32;

Struct_Quaternion_f32 Quaternion_Create(float w, float x, float y, float z);

Struct_Quaternion_f32 Quaternion_Add(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

Struct_Quaternion_f32 Quaternion_Sub(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

Struct_Quaternion_f32 Quaternion_Scale(Struct_Quaternion_f32 q, float scale);

Struct_Quaternion_f32 Quaternion_Mul(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

float Quaternion_Norm(Struct_Quaternion_f32 q);

Struct_Quaternion_f32 Quaternion_Normalize(Struct_Quaternion_f32 q);

Struct_Quaternion_f32 Quaternion_Conjugate(Struct_Quaternion_f32 q);

Struct_Quaternion_f32 Quaternion_Inverse(Struct_Quaternion_f32 q);

Struct_Quaternion_f32 Quaternion_Div(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

Struct_Quaternion_f32 Quaternion_Zero(void);

Struct_Quaternion_f32 Quaternion_Identity(void);

/* Initialize the unit value used by the original default constructor. */
void Quaternion_Default(Struct_Quaternion_f32 *self);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_X(void);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Y(void);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Z(void);

Struct_Quaternion_f32 Quaternion_From_Vector(Struct_Vec3_f32 Vector);

/* Z-Y-X 欧拉角，输入顺序为 yaw、pitch、roll，单位 rad。 */
Struct_Quaternion_f32 Quaternion_From_Euler(Struct_Vec3_f32 euler_angle);

Struct_Quaternion_f32 Quaternion_From_Rotation_Matrix(Struct_Mat3_f32 Rotation_Matrix);

Struct_Quaternion_f32 Quaternion_From_Axis_Angle(Struct_Vec3_f32 Axis, float Angle);

Struct_Vec3_f32 Quaternion_To_Euler(Struct_Quaternion_f32 q);

/* Data[0..2] 为旋转轴，Data[3] 为带符号的主旋转角，单位 rad。 */
Struct_Vec4_f32 Quaternion_To_Axis_Angle(Struct_Quaternion_f32 q);

Struct_Mat3_f32 Quaternion_To_Rotation_Matrix(Struct_Quaternion_f32 q);

Struct_Mat4_f32 Quaternion_To_Self_Matrix(Struct_Quaternion_f32 q);

Struct_Vec3_f32 Quaternion_Rotate_Vector(Struct_Quaternion_f32 q, Struct_Vec3_f32 vector);

Struct_Quaternion_f32 Quaternion_Slerp(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b, float t);

#ifdef __cplusplus
}
#endif

#endif
