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
/**
 * @brief 单精度复数 \f$ z = a + b\mathrm{i} \f$，其中 `Real` 为实部 \f$ a \f$、`Imaginary` 为虚部 \f$ b \f$。
 */
typedef struct Struct_Complex_f32
{
    float Real;
    float Imaginary;
} Struct_Complex_f32;
/**
 * @brief 行主序 \f$ 2 \times 2 \f$ 实矩阵，元素 \f$ (r, c) \f$ 位于 `Data[2 * r + c]`。
 */
typedef struct Struct_Mat2_f32
{
    float Data[4];
} Struct_Mat2_f32;

/** @brief 构造复数 \f$ z = a + b\mathrm{i} \f$。 */
Struct_Complex_f32 Complex_Create(float real, float imaginary);

Struct_Complex_f32 Complex_Zero(void);

Struct_Complex_f32 Complex_Unit_Real(void);

/* Initialize the unit value used by the original default constructor. */
void Complex_Default(Struct_Complex_f32 *self);

Struct_Complex_f32 Complex_Unit_Imaginary(void);

/**
 * @brief 构造辐角为 \f$ \theta \f$ 的单位复数：
 * \f$ e^{\mathrm{i}\theta} = \cos\theta + \mathrm{i}\sin\theta \f$。
 */
Struct_Complex_f32 Complex_Angle_Unit(float angle);

/**
 * @brief 由极坐标模长 \f$ r \f$ 与辐角 \f$ \theta \f$ 构造复数：
 * \f$ z = r e^{\mathrm{i}\theta} = r\cos\theta + \mathrm{i}\, r\sin\theta \f$。
 */
Struct_Complex_f32 Complex_Polar(float modulus, float angle);

/** @brief 复数加法：\f$ a + b = (a_r + b_r) + \mathrm{i}(a_i + b_i) \f$。 */
Struct_Complex_f32 Complex_Add(Struct_Complex_f32 a, Struct_Complex_f32 b);

/** @brief 复数减法：\f$ a - b = (a_r - b_r) + \mathrm{i}(a_i - b_i) \f$。 */
Struct_Complex_f32 Complex_Sub(Struct_Complex_f32 a, Struct_Complex_f32 b);

/** @brief 复数实数倍乘：\f$ s z = s a + \mathrm{i}\, s b \f$。 */
Struct_Complex_f32 Complex_Scale(Struct_Complex_f32 a, float scale);

/**
 * @brief 复数乘法：
 * \f[
 * a b = (a_r b_r - a_i b_i) + \mathrm{i}(a_r b_i + a_i b_r)
 * \f]
 */
Struct_Complex_f32 Complex_Mul(Struct_Complex_f32 a, Struct_Complex_f32 b);

/** @brief 复共轭：\f$ \bar{z} = a - b\mathrm{i} \f$。 */
Struct_Complex_f32 Complex_Conjugate(Struct_Complex_f32 a);

/** @brief 复数模长：\f$ |z| = \sqrt{a^2 + b^2} \f$。 */
float Complex_Norm(Struct_Complex_f32 a);

/** @brief 复数主辐角：\f$ \arg(z) = \operatorname{atan2}(b, a) \in [-\pi, \pi] \f$。 */
float Complex_Angle(Struct_Complex_f32 a);

/** @brief 复数单位化：\f$ \hat{z} = \dfrac{z}{|z|} \f$。 */
Struct_Complex_f32 Complex_Normalize(Struct_Complex_f32 a);

/**
 * @brief 复数倒数（当 \f$ |z|^2 \le \varepsilon \f$ 时退化返回 \f$ 1 + 0\mathrm{i} \f$，\f$ \varepsilon = \mathrm{Matrix\_Compare\_Epsilon} \f$）：
 * \f[
 * z^{-1} =
 * \begin{cases}
 * 1, & |z|^2 \le \varepsilon \\
 * \dfrac{\bar{z}}{|z|^2} = \dfrac{a - b\mathrm{i}}{a^2 + b^2}, & |z|^2 > \varepsilon
 * \end{cases}
 * \f]
 */
Struct_Complex_f32 Complex_Inverse(Struct_Complex_f32 a);

/**
 * @brief 复数除法（当 \f$ |b|^2 \le \varepsilon \f$ 时退化返回被除数 \f$ a \f$）：
 * \f[
 * \frac{a}{b} =
 * \begin{cases}
 * a, & |b|^2 \le \varepsilon \\
 * \dfrac{a \bar{b}}{|b|^2}, & |b|^2 > \varepsilon
 * \end{cases}
 * \f]
 */
Struct_Complex_f32 Complex_Div(Struct_Complex_f32 a, Struct_Complex_f32 b);

/**
 * @brief 复数的 \f$ 2 \times 2 \f$ 实矩阵表示（行主序）：
 * \f[
 * \mathbf{M}(z) =
 * \begin{bmatrix}
 * a & -b \\
 * b & a
 * \end{bmatrix}
 * \f]
 */
Struct_Mat2_f32 Complex_To_Self_Matrix(Struct_Complex_f32 a);

/**
 * @brief 由复数生成二维旋转矩阵 \f$ \mathbf{R}(z) \in SO(2) \f$。
 * \f[
 * \mathbf{R}(z) =
 * \begin{cases}
 * \mathbf{I}_2, & |z|^2 \le \varepsilon \\
 * \dfrac{1}{|z|}
 * \begin{bmatrix}
 * a & -b \\
 * b & a
 * \end{bmatrix}, & |z|^2 > \varepsilon
 * \end{cases}
 * \f]
 */
Struct_Mat2_f32 Complex_To_Rotation_Matrix(Struct_Complex_f32 a);

#ifdef __cplusplus
}
#endif

#endif
