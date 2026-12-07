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
/** @brief 转速单位换算系数：\f$ \frac{2\pi}{60}\;\mathrm{rad/(s\cdot rpm)} \f$。 */
extern const float BASIC_MATH_RPM_TO_RADPS;
/** @brief 角度转弧度系数：\f$ \frac{\pi}{180}\;\mathrm{rad/deg} \f$。 */
extern const float BASIC_MATH_DEG_TO_RAD;
/** @brief 摄氏度转开尔文偏移量：\f$ T_{\mathrm{K}} = T_{\mathrm{C}} + 273.15 \f$。 */
extern const float BASIC_MATH_CELSIUS_TO_KELVIN;

void Basic_Math_Boolean_Logical_Not(bool *Value);

void Basic_Math_Endian_Reverse_16(void *Address);

uint16_t Basic_Math_Endian_Reverse_16_Copy(const void *Source, void *Destination);

void Basic_Math_Endian_Reverse_32(void *Address);

uint32_t Basic_Math_Endian_Reverse_32_Copy(const void *Source, void *Destination);

uint8_t Basic_Math_Sum_8(const uint8_t *Address, uint32_t Length);

uint16_t Basic_Math_Sum_16(const uint16_t *Address, uint32_t Length);

uint32_t Basic_Math_Sum_32(const uint32_t *Address, uint32_t Length);

/**
 * @brief 非归一化 sinc 函数。
 * \f[
 * \operatorname{sinc}(x) =
 * \begin{cases}
 * 1, & |x| \le 2 \varepsilon_{\mathrm{flt}} \\
 * \dfrac{\sin x}{x}, & |x| > 2 \varepsilon_{\mathrm{flt}}
 * \end{cases}
 * \f]
 */
float Basic_Math_Sinc(float x);

/**
 * @brief 将浮点数从区间 \f$ [f_1, f_2] \f$ 限幅线性映射到整数区间 \f$ [n_1, n_2] \f$。
 * \f[
 * r = \operatorname{clip}\!\left(\frac{x - f_1}{f_2 - f_1},\; 0,\; 1\right), \qquad
 * y = \operatorname{trunc}\!\left(n_1 + r (n_2 - n_1)\right)
 * \f]
 * 当输入无效或 \f$ f_1 = f_2 \f$ 时返回 \f$ 0 \f$。
 */
int32_t Basic_Math_Float_To_Int(float x, float Float_1, float Float_2, int32_t Int_1, int32_t Int_2);

/**
 * @brief 将整数从区间 \f$ [n_1, n_2] \f$ 线性映射到浮点区间 \f$ [f_1, f_2] \f$（并限幅至 \f$ [-\mathrm{FLT\_MAX}, \mathrm{FLT\_MAX}] \f$）。
 * \f[
 * y = \operatorname{clip}\!\left(f_1 + \frac{x - n_1}{n_2 - n_1}(f_2 - f_1),\; -\mathrm{FLT\_MAX},\; \mathrm{FLT\_MAX}\right)
 * \f]
 * 当 \f$ n_1 = n_2 \f$ 或输出端点无效时返回 \f$ 0 \f$。
 */
float Basic_Math_Int_To_Float(int32_t x, int32_t Int_1, int32_t Int_2, float Float_1, float Float_2);

bool Basic_Math_Is_Invalid_Float(float x);

/**
 * @brief 将实数按模数 \f$ m > 0 \f$ 归一化到对称区间 \f$ [-m/2,\; m/2) \f$。
 * \f[
 * y = \left(\left(x + \frac{m}{2}\right) \bmod m\right) - \frac{m}{2} \in \left[-\frac{m}{2},\; \frac{m}{2}\right)
 * \f]
 * 其中 \f$ a \bmod m \in [0, m) \f$ 表示非负余数。
 */
float Basic_Math_Modulus_Normalization(float x, float modulus);

static inline Struct_Vec3_f32 Vec3_Create(float x, float y, float z)
{
    Struct_Vec3_f32 result = {{x, y, z}};
    return result;
}

/**
 * @brief 计算三维向量的欧几里得范数 \f$ \|\mathbf{v}\|_2 = \sqrt{v_0^2 + v_1^2 + v_2^2} \f$。
 */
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

/**
 * @brief 行主序 \f$ 3 \times 3 \f$ 矩阵与三维向量相乘：
 * \f$ (\mathbf{M}\mathbf{v})_i = \sum_{k=0}^{2} M_{ik} v_k \f$，\f$ i \in \{0, 1, 2\} \f$。
 */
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

/** @brief 计算单精度浮点数绝对值 \f$ |x| \f$。 */
static inline float Basic_Math_Abs_f32(float x)
{
    return fabsf(x);
}

/** @brief 计算 32 位有符号整数的无符号绝对值 \f$ |x| \f$（避免最小负整数溢出）。 */
static inline uint32_t Basic_Math_Abs_i32(int32_t x)
{
    return x < 0 ? 0u - (uint32_t) x : (uint32_t) x;
}

/**
 * @brief 将单精度浮点数限幅到闭区间 \f$ [x_{\min}, x_{\max}] \f$。
 * \f[
 * \operatorname{clip}(x, x_{\min}, x_{\max}) =
 * \begin{cases}
 * x_{\min}, & x < x_{\min} \\
 * x_{\max}, & x > x_{\max} \\
 * x, & x_{\min} \le x \le x_{\max}
 * \end{cases}
 * \f]
 */
static inline float Basic_Math_Constrain_f32(float x, float min, float max)
{
    return x < min ? min : (x > max ? max : x);
}

/** @brief 原地单精度限幅 \f$ x \leftarrow \operatorname{clip}(x, x_{\min}, x_{\max}) \f$。 */
static inline float Basic_Math_Constrain_Ptr_f32(float *x, float min, float max)
{
    *x = Basic_Math_Constrain_f32(*x, min, max);
    return *x;
}

/** @brief 32 位有符号整数限幅 \f$ \operatorname{clip}(x, x_{\min}, x_{\max}) \f$。 */
static inline int32_t Basic_Math_Constrain_i32(int32_t x, int32_t min, int32_t max)
{
    return x < min ? min : (x > max ? max : x);
}

/** @brief 原地 32 位有符号整数限幅 \f$ x \leftarrow \operatorname{clip}(x, x_{\min}, x_{\max}) \f$。 */
static inline int32_t Basic_Math_Constrain_Ptr_i32(int32_t *x, int32_t min, int32_t max)
{
    *x = Basic_Math_Constrain_i32(*x, min, max);
    return *x;
}

/** @brief 双精度浮点数限幅 \f$ \operatorname{clip}(x, x_{\min}, x_{\max}) \f$。 */
static inline double Basic_Math_Constrain_f64(double x, double min, double max)
{
    return x < min ? min : (x > max ? max : x);
}

/** @brief 原地双精度限幅 \f$ x \leftarrow \operatorname{clip}(x, x_{\min}, x_{\max}) \f$。 */
static inline double Basic_Math_Constrain_Ptr_f64(double *x, double min, double max)
{
    *x = Basic_Math_Constrain_f64(*x, min, max);
    return *x;
}

#ifdef __cplusplus
}
#endif

#endif
