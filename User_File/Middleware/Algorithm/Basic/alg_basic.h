/**
 * @file alg_basic.h
 * @author yssickjgd 1345578933@qq.com
 * @brief 一些极其简易的数学
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-11-10 1.1 修改成cpp
 * @date 2025-09-23 2.1 引入NaN判断
 *
 * @copyright Copyright (c) 2023-2025
 *
 */

#ifndef ALG_BASIC_H
#define ALG_BASIC_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <math.h>
#include <float.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Struct_Vec2_f32
{
    float Data[2];
} Struct_Vec2_f32;
typedef struct Struct_Vec3_f32
{
    float Data[3];
} Struct_Vec3_f32;
/* 行主序，元素 (row, col) 位于 Data[3 * row + col]。 */
typedef struct Struct_Mat3_f32
{
    float Data[9];
} Struct_Mat3_f32;

/* 矩阵比较与几何退化检测共享此容差，默认 1e-6f。 */
extern float Matrix_Compare_Epsilon;
extern const float BASIC_MATH_RPM_TO_RADPS;
extern const float BASIC_MATH_DEG_TO_RAD;
extern const float BASIC_MATH_CELSIUS_TO_KELVIN;

void Basic_Math_Boolean_Logical_Not(bool *Value);

void Basic_Math_Endian_Reverse_16(void *Address);

uint16_t Basic_Math_Endian_Reverse_16_Copy(const void *Source, void *Destination);

void Basic_Math_Endian_Reverse_32(void *Address);

uint32_t Basic_Math_Endian_Reverse_32_Copy(const void *Source, void *Destination);

uint8_t Basic_Math_Sum_8(const uint8_t *Address, uint32_t Length);

uint16_t Basic_Math_Sum_16(const uint16_t *Address, uint32_t Length);

uint32_t Basic_Math_Sum_32(const uint32_t *Address, uint32_t Length);

float Basic_Math_Sinc(float x);

int32_t Basic_Math_Float_To_Int(float x, float Float_1, float Float_2, int32_t Int_1, int32_t Int_2);

float Basic_Math_Int_To_Float(int32_t x, int32_t Int_1, int32_t Int_2, float Float_1, float Float_2);

bool Basic_Math_Is_Invalid_Float(float x);

float Basic_Math_Modulus_Normalization(float x, float modulus);

static inline Struct_Vec3_f32 Vec3_Create(float x, float y, float z)
{
    Struct_Vec3_f32 result = {{x, y, z}};
    return result;
}

static inline float Vec3_Norm(Struct_Vec3_f32 v)
{
    return sqrtf(v.Data[0] * v.Data[0] + v.Data[1] * v.Data[1] + v.Data[2] * v.Data[2]);
}

static inline bool Vec3_Is_Finite(Struct_Vec3_f32 v)
{
    return isfinite(v.Data[0]) && isfinite(v.Data[1]) && isfinite(v.Data[2]);
}

static inline Struct_Mat3_f32 Mat3_Identity(void)
{
    Struct_Mat3_f32 result = {{1, 0, 0, 0, 1, 0, 0, 0, 1}};
    return result;
}

static inline Struct_Vec3_f32 Mat3_Mul_Vector(Struct_Mat3_f32 matrix, Struct_Vec3_f32 v)
{
    Struct_Vec3_f32 result = {{0}};
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t k = 0; k < 3; ++k)
        {
            result.Data[row] += matrix.Data[3 * row + k] * v.Data[k];
        }
    }
    return result;
}

static inline float Basic_Math_Abs_f32(float x)
{
    return fabsf(x);
}

static inline uint32_t Basic_Math_Abs_i32(int32_t x)
{
    return x < 0 ? 0u - (uint32_t) x : (uint32_t) x;
}

static inline float Basic_Math_Constrain_f32(float x, float min, float max)
{
    return x < min ? min : (x > max ? max : x);
}

static inline float Basic_Math_Constrain_Ptr_f32(float *x, float min, float max)
{
    *x = Basic_Math_Constrain_f32(*x, min, max);
    return *x;
}

static inline int32_t Basic_Math_Constrain_i32(int32_t x, int32_t min, int32_t max)
{
    return x < min ? min : (x > max ? max : x);
}

static inline int32_t Basic_Math_Constrain_Ptr_i32(int32_t *x, int32_t min, int32_t max)
{
    *x = Basic_Math_Constrain_i32(*x, min, max);
    return *x;
}

static inline double Basic_Math_Constrain_f64(double x, double min, double max)
{
    return x < min ? min : (x > max ? max : x);
}

static inline double Basic_Math_Constrain_Ptr_f64(double *x, double min, double max)
{
    *x = Basic_Math_Constrain_f64(*x, min, max);
    return *x;
}

#ifdef __cplusplus
}
#endif

#endif
