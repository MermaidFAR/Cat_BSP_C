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
/**
 * @brief 标量在前，Data 顺序为 w、x、y、z。
 * @details 表示 Hamilton 四元数 \f$ \mathbf{q} = (w, x, y, z) = w + x\mathbf{i} + y\mathbf{j} + z\mathbf{k} \f$。
 */
typedef struct Struct_Quaternion_f32
{
    float Data[4];
} Struct_Quaternion_f32;
typedef struct Struct_Vec4_f32
{
    float Data[4];
} Struct_Vec4_f32;
/** @brief 行主序 \f$ 4 \times 4 \f$ 实矩阵。 */
typedef struct Struct_Mat4_f32
{
    float Data[16];
} Struct_Mat4_f32;

/** @brief 构造四元数 \f$ \mathbf{q} = (w, x, y, z) \f$。 */
Struct_Quaternion_f32 Quaternion_Create(float w, float x, float y, float z);

/** @brief 四元数逐分量加法：\f$ \mathbf{a} + \mathbf{b} \f$。 */
Struct_Quaternion_f32 Quaternion_Add(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

/** @brief 四元数逐分量减法：\f$ \mathbf{a} - \mathbf{b} \f$。 */
Struct_Quaternion_f32 Quaternion_Sub(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

/** @brief 四元数标量倍乘：\f$ s \mathbf{q} \f$。 */
Struct_Quaternion_f32 Quaternion_Scale(Struct_Quaternion_f32 q, float scale);

/**
 * @brief Hamilton 四元数乘法 \f$ \mathbf{p} \otimes \mathbf{q} \f$（分量顺序 \f$ (w, x, y, z) \f$）：
 * \f[
 * \mathbf{p} \otimes \mathbf{q} =
 * \begin{bmatrix}
 * p_0 q_0 - p_1 q_1 - p_2 q_2 - p_3 q_3 \\
 * p_0 q_1 + p_1 q_0 + p_2 q_3 - p_3 q_2 \\
 * p_0 q_2 - p_1 q_3 + p_2 q_0 + p_3 q_1 \\
 * p_0 q_3 + p_1 q_2 - p_2 q_1 + p_3 q_0
 * \end{bmatrix}
 * \f]
 */
Struct_Quaternion_f32 Quaternion_Mul(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

/** @brief 四元数欧几里得范数：\f$ \|\mathbf{q}\| = \sqrt{w^2 + x^2 + y^2 + z^2} \f$。 */
float Quaternion_Norm(Struct_Quaternion_f32 q);

/** @brief 四元数单位化：\f$ \hat{\mathbf{q}} = \dfrac{\mathbf{q}}{\|\mathbf{q}\|} \f$。 */
Struct_Quaternion_f32 Quaternion_Normalize(Struct_Quaternion_f32 q);

/** @brief 四元数共轭：\f$ \mathbf{q}^* = (w, -x, -y, -z) \f$。 */
Struct_Quaternion_f32 Quaternion_Conjugate(Struct_Quaternion_f32 q);

/**
 * @brief 四元数求逆（零四元数返回全 NaN）：
 * \f[
 * \mathbf{q}^{-1} = \frac{\mathbf{q}^*}{\|\mathbf{q}\|^2}, \qquad \|\mathbf{q}\|^2 > 0
 * \f]
 */
Struct_Quaternion_f32 Quaternion_Inverse(Struct_Quaternion_f32 q);

/**
 * @brief 四元数右除（除数模平方为零时返回全 NaN）：
 * \f[
 * \mathbf{a} \oslash \mathbf{b} = \mathbf{a} \otimes \mathbf{b}^{-1} = \frac{\mathbf{a} \otimes \mathbf{b}^*}{\|\mathbf{b}\|^2}
 * \f]
 */
Struct_Quaternion_f32 Quaternion_Div(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b);

Struct_Quaternion_f32 Quaternion_Zero(void);

Struct_Quaternion_f32 Quaternion_Identity(void);

/* Initialize the unit value used by the original default constructor. */
void Quaternion_Default(Struct_Quaternion_f32 *self);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_X(void);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Y(void);

Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Z(void);

/** @brief 由三维向量构造纯四元数 \f$ (0, v_x, v_y, v_z) \f$。 */
Struct_Quaternion_f32 Quaternion_From_Vector(Struct_Vec3_f32 Vector);

/**
 * @brief Z-Y-X 欧拉角，输入顺序为 yaw、pitch、roll，单位 rad。
 * @details 令半角三角值 \f$ c_\alpha = \cos(\alpha / 2),\; s_\alpha = \sin(\alpha / 2) \f$
 * （\f$ \alpha \in \{\psi, \theta, \phi\} \f$ 分别对应 yaw、pitch、roll）：
 * \f[
 * \mathbf{q} =
 * \begin{bmatrix}
 * c_\psi c_\theta c_\phi + s_\psi s_\theta s_\phi \\
 * c_\psi c_\theta s_\phi - s_\psi s_\theta c_\phi \\
 * c_\psi s_\theta c_\phi + s_\psi c_\theta s_\phi \\
 * s_\psi c_\theta c_\phi - c_\psi s_\theta s_\phi
 * \end{bmatrix}
 * \f]
 */
Struct_Quaternion_f32 Quaternion_From_Euler(Struct_Vec3_f32 euler_angle);

/**
 * @brief 由行主序 \f$ 3 \times 3 \f$ 旋转矩阵 \f$ \mathbf{R} \in SO(3) \f$ 按最大主元四分支提取单位四元数（奇异或非有限输入返回单位四元数）。
 */
Struct_Quaternion_f32 Quaternion_From_Rotation_Matrix(Struct_Mat3_f32 Rotation_Matrix);

/**
 * @brief 由单位旋转轴 \f$ \hat{\mathbf{u}} \f$ 与旋转角 \f$ \theta \f$ 构造单位四元数：
 * \f[
 * \mathbf{q} = \left(\cos\frac{\theta}{2},\; \hat{\mathbf{u}}\sin\frac{\theta}{2}\right)
 * \f]
 */
Struct_Quaternion_f32 Quaternion_From_Axis_Angle(Struct_Vec3_f32 Axis, float Angle);

/**
 * @brief 单位化四元数后转换为 Z-Y-X 欧拉角 \f$ (\psi, \theta, \phi) \f$（yaw, pitch, roll）。
 * @details 常规情形（\f$ |2(q_0 q_2 - q_3 q_1)| < 1 - 10^{-6} \f$）：
 * \f[
 * \begin{aligned}
 * \psi &= \operatorname{atan2}\!\left(2(q_0 q_3 + q_1 q_2),\; 1 - 2(q_2^2 + q_3^2)\right) \\
 * \theta &= \arcsin\!\left(2(q_0 q_2 - q_3 q_1)\right) \\
 * \phi &= \operatorname{atan2}\!\left(2(q_0 q_1 + q_2 q_3),\; 1 - 2(q_1^2 + q_2^2)\right)
 * \end{aligned}
 * \f]
 * 万向节死锁邻域（\f$ |2(q_0 q_2 - q_3 q_1)| \ge 1 - 10^{-6} \f$）取 \f$ \theta = \pm \frac{\pi}{2},\; \phi = 0 \f$。
 */
Struct_Vec3_f32 Quaternion_To_Euler(Struct_Quaternion_f32 q);

/**
 * @brief Data[0..2] 为旋转轴，Data[3] 为带符号的主旋转角，单位 rad。
 * @details 先将 \f$ \mathbf{q} \f$ 归一化并规范至 \f$ q_0 \ge 0 \f$，取 \f$ \theta = 2\arccos(\operatorname{clip}(q_0, -1, 1)) \f$、
 * \f$ \hat{\mathbf{u}} = (q_1, q_2, q_3) / \sqrt{\max(0, 1 - q_0^2)} \f$；当 \f$ q_1 < 0 \f$ 时同时取反 \f$ \hat{\mathbf{u}} \f$ 与 \f$ \theta \f$。
 */
Struct_Vec4_f32 Quaternion_To_Axis_Angle(Struct_Quaternion_f32 q);

/**
 * @brief 由四元数（内部先单位化为 \f$ \hat{\mathbf{q}} = (q_0, q_1, q_2, q_3) \f$）生成 \f$ 3 \times 3 \f$ 旋转矩阵：
 * \f[
 * \mathbf{R}(\hat{\mathbf{q}}) =
 * \begin{bmatrix}
 * 1 - 2(q_2^2 + q_3^2) & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
 * 2(q_1 q_2 + q_0 q_3) & 1 - 2(q_1^2 + q_3^2) & 2(q_2 q_3 - q_0 q_1) \\
 * 2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & 1 - 2(q_1^2 + q_2^2)
 * \end{bmatrix}
 * \f]
 */
Struct_Mat3_f32 Quaternion_To_Rotation_Matrix(Struct_Quaternion_f32 q);

/**
 * @brief 生成四元数左乘矩阵 \f$ \mathbf{L}(\mathbf{q}) \f$，满足 \f$ \mathbf{L}(\mathbf{q})\mathbf{p} = \mathbf{q} \otimes \mathbf{p} \f$：
 * \f[
 * \mathbf{L}(\mathbf{q}) =
 * \begin{bmatrix}
 * w & -x & -y & -z \\
 * x & w & -z & y \\
 * y & z & w & -x \\
 * z & -y & x & w
 * \end{bmatrix}
 * \f]
 */
Struct_Mat4_f32 Quaternion_To_Self_Matrix(Struct_Quaternion_f32 q);

/**
 * @brief 用四元数旋转三维向量：\f$ \mathbf{v}' = \mathbf{R}(\hat{\mathbf{q}})\mathbf{v} \f$。
 */
Struct_Vec3_f32 Quaternion_Rotate_Vector(Struct_Quaternion_f32 q, Struct_Vec3_f32 vector);

/**
 * @brief 球面线性插值（SLERP），自动沿最短弧翻号并在小夹角时退化为归一化线性插值。
 * @details 令单位四元数 \f$ \hat{\mathbf{a}}, \hat{\mathbf{b}} \f$ 经最短弧调整后满足 \f$ c = \hat{\mathbf{a}} \cdot \hat{\mathbf{b}} \ge 0 \f$，
 * 夹角 \f$ \Omega = \arccos(c) \f$：
 * \f[
 * \operatorname{slerp}(\hat{\mathbf{a}}, \hat{\mathbf{b}}, t) =
 * \begin{cases}
 * \dfrac{(1 - t)\hat{\mathbf{a}} + t\hat{\mathbf{b}}}{\|(1 - t)\hat{\mathbf{a}} + t\hat{\mathbf{b}}\|}, & c \ge 0.9995 \\
 * \dfrac{\sin\!\left((1 - t)\Omega\right)\hat{\mathbf{a}} + \sin(t\Omega)\hat{\mathbf{b}}}{\sin\Omega}, & c < 0.9995
 * \end{cases}
 * \f]
 */
Struct_Quaternion_f32 Quaternion_Slerp(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b, float t);

#ifdef __cplusplus
}
#endif

#endif
