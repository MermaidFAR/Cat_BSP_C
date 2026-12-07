/**
 * @file alg_quaternion.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 四元数计算相关支持库
 * @version 0.1
 * @date 2025-08-22 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#include "alg_quaternion.h"

Struct_Quaternion_f32 Quaternion_Create(float w, float x, float y, float z)
{
    Struct_Quaternion_f32 q = {{w, x, y, z}};
    return q;
}

Struct_Quaternion_f32 Quaternion_Add(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b)
{
    for (size_t i = 0; i < 4; ++i)
    {
        a.Data[i] += b.Data[i];
    }
    return a;
}

Struct_Quaternion_f32 Quaternion_Sub(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b)
{
    for (size_t i = 0; i < 4; ++i)
    {
        a.Data[i] -= b.Data[i];
    }
    return a;
}

Struct_Quaternion_f32 Quaternion_Scale(Struct_Quaternion_f32 q, float scale)
{
    for (size_t i = 0; i < 4; ++i)
    {
        q.Data[i] *= scale;
    }
    return q;
}

/**
 * @brief 计算 Hamilton 四元数乘积 \f$ \mathbf{p} \otimes \mathbf{q} \f$。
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
Struct_Quaternion_f32 Quaternion_Mul(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b)
{
    const float *p = a.Data;
    const float *q = b.Data;
    return Quaternion_Create(p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
                             p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
                             p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
                             p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]);
}

static float norm_squared(Struct_Quaternion_f32 q)
{
    return q.Data[0] * q.Data[0] + q.Data[1] * q.Data[1] + q.Data[2] * q.Data[2] + q.Data[3] * q.Data[3];
}

float Quaternion_Norm(Struct_Quaternion_f32 q)
{
    return sqrtf(norm_squared(q));
}

Struct_Quaternion_f32 Quaternion_Normalize(Struct_Quaternion_f32 q)
{
    return Quaternion_Scale(q, 1.0f / Quaternion_Norm(q));
}

Struct_Quaternion_f32 Quaternion_Conjugate(Struct_Quaternion_f32 q)
{
    return Quaternion_Create(q.Data[0], -q.Data[1], -q.Data[2], -q.Data[3]);
}

/**
 * @brief 计算四元数逆 \f$ \mathbf{q}^{-1} = \dfrac{\mathbf{q}^*}{\|\mathbf{q}\|^2} \f$（\f$ \|\mathbf{q}\|^2 = 0 \f$ 时返回全 NaN）。
 */
Struct_Quaternion_f32 Quaternion_Inverse(Struct_Quaternion_f32 q)
{
    float squared = norm_squared(q);
    if (squared == 0.0f)
    {
        return Quaternion_Create(NAN, NAN, NAN, NAN);
    }
    return Quaternion_Scale(Quaternion_Conjugate(q), 1.0f / squared);
}

/**
 * @brief 计算四元数右除 \f$ \mathbf{a} \otimes \mathbf{b}^{-1} = \dfrac{\mathbf{a} \otimes \mathbf{b}^*}{\|\mathbf{b}\|^2} \f$（\f$ \|\mathbf{b}\|^2 = 0 \f$ 时返回全 NaN）。
 */
Struct_Quaternion_f32 Quaternion_Div(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b)
{
    float squared = norm_squared(b);
    if (squared == 0.0f)
    {
        return Quaternion_Create(NAN, NAN, NAN, NAN);
    }
    return Quaternion_Scale(Quaternion_Mul(a, Quaternion_Conjugate(b)), 1.0f / squared);
}
/** @brief 获取零四元数
 *
 */
Struct_Quaternion_f32 Quaternion_Zero(void)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 0.0f;
    result.Data[1] = 0.0f;
    result.Data[2] = 0.0f;
    result.Data[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位实四元数
 *
 */
Struct_Quaternion_f32 Quaternion_Identity(void)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 1.0f;
    result.Data[1] = 0.0f;
    result.Data[2] = 0.0f;
    result.Data[3] = 0.0f;
    return (result);
}

void Quaternion_Default(Struct_Quaternion_f32 *self)
{
    *self = Quaternion_Identity();
}

/**
 * @brief 获取单位虚四元数X
 *
 */
Struct_Quaternion_f32 Quaternion_Unit_Imaginary_X(void)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 0.0f;
    result.Data[1] = 1.0f;
    result.Data[2] = 0.0f;
    result.Data[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位虚四元数Y
 *
 */
Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Y(void)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 0.0f;
    result.Data[1] = 0.0f;
    result.Data[2] = 1.0f;
    result.Data[3] = 0.0f;
    return (result);
}

/**
 * @brief 获取单位虚四元数Z
 *
 */
Struct_Quaternion_f32 Quaternion_Unit_Imaginary_Z(void)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 0.0f;
    result.Data[1] = 0.0f;
    result.Data[2] = 0.0f;
    result.Data[3] = 1.0f;
    return (result);
}

/** @brief 根据三维向量获取纯四元数
 *
 * @param Vector 三维向量
 * @return Struct_Quaternion_f32 纯四元数
 */
Struct_Quaternion_f32 Quaternion_From_Vector(Struct_Vec3_f32 Vector)
{
    Struct_Quaternion_f32 result;
    result.Data[0] = 0.0f;
    result.Data[1] = Vector.Data[0];
    result.Data[2] = Vector.Data[1];
    result.Data[3] = Vector.Data[2];
    return (result);
}

/**
 * @brief 根据 Z-Y-X 欧拉角（偏航、俯仰、横滚，单位弧度）获取四元数
 * @details 令 \f$ c_\alpha = \cos(\alpha / 2),\; s_\alpha = \sin(\alpha / 2) \f$（\f$ \alpha \in \{\psi, \theta, \phi\} \f$）：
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
Struct_Quaternion_f32 Quaternion_From_Euler(Struct_Vec3_f32 euler_angle)
{
    const float half_yaw = 0.5f * euler_angle.Data[0];
    const float half_pitch = 0.5f * euler_angle.Data[1];
    const float half_roll = 0.5f * euler_angle.Data[2];
    const float cy = cosf(half_yaw);
    const float sy = sinf(half_yaw);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    return Quaternion_Create(cy * cp * cr + sy * sp * sr, cy * cp * sr - sy * sp * cr,
                             cy * sp * cr + sy * cp * sr, sy * cp * cr - cy * sp * sr);
}

/**
 * @brief 根据旋转矩阵获取四元数
 * @details 按迹 \f$ \operatorname{tr}(\mathbf{R}) \f$ 与对角元 \f$ R_{00}, R_{11}, R_{22} \f$ 的最大主元分支计算：
 * \f[
 * \begin{cases}
 * s = 2\sqrt{1 + R_{00} + R_{11} + R_{22}},\;
 * \mathbf{q} = \left(\dfrac{s}{4},\; \dfrac{R_{21} - R_{12}}{s},\; \dfrac{R_{02} - R_{20}}{s},\; \dfrac{R_{10} - R_{01}}{s}\right), & \operatorname{tr}(\mathbf{R}) > 0 \\
 * s = 2\sqrt{1 + R_{00} - R_{11} - R_{22}},\;
 * \mathbf{q} = \left(\dfrac{R_{21} - R_{12}}{s},\; \dfrac{s}{4},\; \dfrac{R_{01} + R_{10}}{s},\; \dfrac{R_{02} + R_{20}}{s}\right), & R_{00} \ge R_{11}, R_{22} \\
 * s = 2\sqrt{1 + R_{11} - R_{00} - R_{22}},\;
 * \mathbf{q} = \left(\dfrac{R_{02} - R_{20}}{s},\; \dfrac{R_{01} + R_{10}}{s},\; \dfrac{s}{4},\; \dfrac{R_{12} + R_{21}}{s}\right), & R_{11} \ge R_{00}, R_{22} \\
 * s = 2\sqrt{1 + R_{22} - R_{00} - R_{11}},\;
 * \mathbf{q} = \left(\dfrac{R_{10} - R_{01}}{s},\; \dfrac{R_{02} + R_{20}}{s},\; \dfrac{R_{12} + R_{21}}{s},\; \dfrac{s}{4}\right), & \text{otherwise}
 * \end{cases}
 * \f]
 *
 * @param Rotation_Matrix 3x3旋转矩阵
 * @return Struct_Quaternion_f32 四元数
 */
Struct_Quaternion_f32 Quaternion_From_Rotation_Matrix(Struct_Mat3_f32 Rotation_Matrix)
{
    for (size_t i = 0; i < 9; ++i)
    {
        if (!isfinite(Rotation_Matrix.Data[i]))
        {
            return Quaternion_Identity();
        }
    }

    static const float MIN_PIVOT_SCALE = 1.0e-6f;
    Struct_Quaternion_f32 result;
    const float trace = (Rotation_Matrix.Data[0] + Rotation_Matrix.Data[4] + Rotation_Matrix.Data[8]);

    if (trace > 0.0f)
    {
        const float radicand = trace + 1.0f;
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return Quaternion_Identity();
        }
        result.Data[0] = 0.25f * s;
        result.Data[1] = (Rotation_Matrix.Data[7] - Rotation_Matrix.Data[5]) / s;
        result.Data[2] = (Rotation_Matrix.Data[2] - Rotation_Matrix.Data[6]) / s;
        result.Data[3] = (Rotation_Matrix.Data[3] - Rotation_Matrix.Data[1]) / s;
    }
    else if (Rotation_Matrix.Data[0] >= Rotation_Matrix.Data[4] && Rotation_Matrix.Data[0] >= Rotation_Matrix.Data[8])
    {
        const float radicand = 1.0f + Rotation_Matrix.Data[0] - Rotation_Matrix.Data[4] - Rotation_Matrix.Data[8];
        if (radicand <= 0.0f)
        {
            return Quaternion_Identity();
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return Quaternion_Identity();
        }
        result.Data[0] = (Rotation_Matrix.Data[7] - Rotation_Matrix.Data[5]) / s;
        result.Data[1] = 0.25f * s;
        result.Data[2] = (Rotation_Matrix.Data[1] + Rotation_Matrix.Data[3]) / s;
        result.Data[3] = (Rotation_Matrix.Data[2] + Rotation_Matrix.Data[6]) / s;
    }
    else if (Rotation_Matrix.Data[4] >= Rotation_Matrix.Data[8] && Rotation_Matrix.Data[4] >= Rotation_Matrix.Data[0])
    {
        const float radicand = 1.0f + Rotation_Matrix.Data[4] - Rotation_Matrix.Data[0] - Rotation_Matrix.Data[8];
        if (radicand <= 0.0f)
        {
            return Quaternion_Identity();
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return Quaternion_Identity();
        }
        result.Data[0] = (Rotation_Matrix.Data[2] - Rotation_Matrix.Data[6]) / s;
        result.Data[1] = (Rotation_Matrix.Data[1] + Rotation_Matrix.Data[3]) / s;
        result.Data[2] = 0.25f * s;
        result.Data[3] = (Rotation_Matrix.Data[5] + Rotation_Matrix.Data[7]) / s;
    }
    else
    {
        const float radicand = 1.0f + Rotation_Matrix.Data[8] - Rotation_Matrix.Data[0] - Rotation_Matrix.Data[4];
        if (radicand <= 0.0f)
        {
            return Quaternion_Identity();
        }
        const float s = sqrtf(radicand) * 2.0f;
        if (!isfinite(s) || s <= MIN_PIVOT_SCALE)
        {
            return Quaternion_Identity();
        }
        result.Data[0] = (Rotation_Matrix.Data[3] - Rotation_Matrix.Data[1]) / s;
        result.Data[1] = (Rotation_Matrix.Data[2] + Rotation_Matrix.Data[6]) / s;
        result.Data[2] = (Rotation_Matrix.Data[5] + Rotation_Matrix.Data[7]) / s;
        result.Data[3] = 0.25f * s;
    }

    return (result);
}

/**
 * @brief 根据旋转轴与旋转角度获取四元数：\f$ \mathbf{q} = \left(\cos\dfrac{\theta}{2},\; \hat{\mathbf{u}}\sin\dfrac{\theta}{2}\right) \f$
 *
 * @param Axis 旋转轴, 单位向量
 * @param Angle 旋转角度, 单位弧度
 * @return Struct_Quaternion_f32 四元数
 */
Struct_Quaternion_f32 Quaternion_From_Axis_Angle(Struct_Vec3_f32 Axis, float Angle)
{
    Struct_Quaternion_f32 result;
    float half_angle = Angle * 0.5f;
    float cos_half_angle = cosf(half_angle);
    float sin_half_angle = sinf(half_angle);
    result.Data[0] = cos_half_angle;
    result.Data[1] = Axis.Data[0] * sin_half_angle;
    result.Data[2] = Axis.Data[1] * sin_half_angle;
    result.Data[3] = Axis.Data[2] * sin_half_angle;
    return (result);
}

/**
 * @brief 将四元数转换为 Z-Y-X 欧拉角 \f$ (\psi, \theta, \phi) \f$（内部先单位化，\f$ \|\mathbf{q}\|^2 \le \varepsilon \f$ 时返回零向量）。
 * @details 令 \f$ s_\theta = 2(q_0 q_2 - q_3 q_1) \f$：
 * \f[
 * (\psi, \theta, \phi) =
 * \begin{cases}
 * \left(\operatorname{atan2}\!\left(2(q_0 q_3 - q_1 q_2),\; 1 - 2(q_1^2 + q_3^2)\right),\; \operatorname{sgn}(s_\theta)\dfrac{\pi}{2},\; 0\right), & |s_\theta| \ge 1 - 10^{-6} \\
 * \left(\operatorname{atan2}\!\left(2(q_0 q_3 + q_1 q_2),\; 1 - 2(q_2^2 + q_3^2)\right),\; \arcsin(s_\theta),\; \operatorname{atan2}\!\left(2(q_0 q_1 + q_2 q_3),\; 1 - 2(q_1^2 + q_2^2)\right)\right), & |s_\theta| < 1 - 10^{-6}
 * \end{cases}
 * \f]
 */
Struct_Vec3_f32 Quaternion_To_Euler(Struct_Quaternion_f32 q)
{
    Struct_Vec3_f32 result = {{0}};
    float modulus_square = q.Data[0] * q.Data[0] + q.Data[1] * q.Data[1] + q.Data[2] * q.Data[2] + q.Data[3] * q.Data[3];
    if (modulus_square <= Matrix_Compare_Epsilon)
    {
        return (result);
    }
    float modulus = 1.0f / sqrtf(modulus_square);
    float q0 = q.Data[0] * modulus;
    float q1 = q.Data[1] * modulus;
    float q2 = q.Data[2] * modulus;
    float q3 = q.Data[3] * modulus;
    float sin_pitch = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sin_pitch) >= 1.0f - 1e-6f)
    {
        result.Data[0] = atan2f(2.0f * (q0 * q3 - q1 * q2), 1.0f - 2.0f * (q1 * q1 + q3 * q3));
        result.Data[1] = (sin_pitch > 0.0f) ? PI / 2.0f : -PI / 2.0f;
        result.Data[2] = 0.0f;
    }
    else
    {
        result.Data[0] = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
        result.Data[1] = asinf(sin_pitch);
        result.Data[2] = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    }
    return (result);
}

/**
 * @brief 将四元数转换为轴角表示 \f$ (\hat{\mathbf{u}}, \theta) \f$（先规范至 \f$ q_0 \ge 0 \f$，且当 \f$ q_1 < 0 \f$ 时同步翻转轴与角符号）。
 * \f[
 * \theta = 2\arccos(\operatorname{clip}(q_0, -1, 1)), \qquad
 * \hat{\mathbf{u}} = \frac{(q_1, q_2, q_3)}{\sqrt{\max(0, 1 - q_0^2)}}
 * \f]
 */
Struct_Vec4_f32 Quaternion_To_Axis_Angle(Struct_Quaternion_f32 q)
{
    Struct_Vec4_f32 result = {{0}};
    float modulus_square = q.Data[0] * q.Data[0] + q.Data[1] * q.Data[1] + q.Data[2] * q.Data[2] + q.Data[3] * q.Data[3];
    if (modulus_square <= Matrix_Compare_Epsilon)
    {
        result.Data[0] = 1.0f;
        return (result);
    }
    const float modulus = ((q.Data[0] < 0.0f) ? -1.0f : 1.0f) / sqrtf(modulus_square);
    const float q0 = Basic_Math_Constrain_f32(q.Data[0] * modulus, -1.0f, 1.0f);
    float q1 = q.Data[1] * modulus;
    float q2 = q.Data[2] * modulus;
    float q3 = q.Data[3] * modulus;
    result.Data[3] = 2.0f * acosf(q0);
    const float sin_half_angle = sqrtf(fmaxf(0.0f, 1.0f - q0 * q0));
    if (sin_half_angle <= Matrix_Compare_Epsilon)
    {
        result.Data[0] = 1.0f;
        result.Data[1] = 0.0f;
        result.Data[2] = 0.0f;
    }
    else
    {
        float inv_sin_half_angle = 1.0f / sin_half_angle;
        if (q1 < 0.0f)
        {
            inv_sin_half_angle = -inv_sin_half_angle;
            result.Data[3] = -result.Data[3];
        }
        result.Data[0] = q1 * inv_sin_half_angle;
        result.Data[1] = q2 * inv_sin_half_angle;
        result.Data[2] = q3 * inv_sin_half_angle;
    }
    return (result);
}

/**
 * @brief 将四元数转换为 \f$ 3 \times 3 \f$ 旋转矩阵（\f$ \|\mathbf{q}\|^2 \le \varepsilon \f$ 时返回 \f$ \mathbf{I}_3 \f$）。
 * \f[
 * \mathbf{R}(\hat{\mathbf{q}}) =
 * \begin{bmatrix}
 * 1 - 2(q_2^2 + q_3^2) & 2(q_1 q_2 - q_0 q_3) & 2(q_1 q_3 + q_0 q_2) \\
 * 2(q_1 q_2 + q_0 q_3) & 1 - 2(q_1^2 + q_3^2) & 2(q_2 q_3 - q_0 q_1) \\
 * 2(q_1 q_3 - q_0 q_2) & 2(q_2 q_3 + q_0 q_1) & 1 - 2(q_1^2 + q_2^2)
 * \end{bmatrix}
 * \f]
 */
Struct_Mat3_f32 Quaternion_To_Rotation_Matrix(Struct_Quaternion_f32 q)
{
    Struct_Mat3_f32 result = {{0}};
    float modulus_square = q.Data[0] * q.Data[0] + q.Data[1] * q.Data[1] + q.Data[2] * q.Data[2] + q.Data[3] * q.Data[3];
    if (modulus_square <= Matrix_Compare_Epsilon)
    {
        return (Mat3_Identity());
    }
    float modulus = 1.0f / sqrtf(modulus_square);
    float q0 = q.Data[0] * modulus;
    float q1 = q.Data[1] * modulus;
    float q2 = q.Data[2] * modulus;
    float q3 = q.Data[3] * modulus;
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q1 = q1 * q1;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q2 = q2 * q2;
    float q2q3 = q2 * q3;
    float q3q3 = q3 * q3;
    result.Data[0] = 1.0f - 2.0f * (q2q2 + q3q3);
    result.Data[1] = 2.0f * (q1q2 - q0q3);
    result.Data[2] = 2.0f * (q1q3 + q0q2);
    result.Data[3] = 2.0f * (q1q2 + q0q3);
    result.Data[4] = 1.0f - 2.0f * (q1q1 + q3q3);
    result.Data[5] = 2.0f * (q2q3 - q0q1);
    result.Data[6] = 2.0f * (q1q3 - q0q2);
    result.Data[7] = 2.0f * (q2q3 + q0q1);
    result.Data[8] = 1.0f - 2.0f * (q1q1 + q2q2);
    return (result);
}

/**
 * @brief 生成四元数左乘矩阵 \f$ \mathbf{L}(\mathbf{q}) \f$，满足 \f$ \mathbf{L}(\mathbf{q})\mathbf{p} = \mathbf{q} \otimes \mathbf{p} \f$。
 */
Struct_Mat4_f32 Quaternion_To_Self_Matrix(Struct_Quaternion_f32 q)
{
    Struct_Mat4_f32 result = {{0}};
    result.Data[0] = q.Data[0];
    result.Data[1] = -q.Data[1];
    result.Data[2] = -q.Data[2];
    result.Data[3] = -q.Data[3];
    result.Data[4] = q.Data[1];
    result.Data[5] = q.Data[0];
    result.Data[6] = -q.Data[3];
    result.Data[7] = q.Data[2];
    result.Data[8] = q.Data[2];
    result.Data[9] = q.Data[3];
    result.Data[10] = q.Data[0];
    result.Data[11] = -q.Data[1];
    result.Data[12] = q.Data[3];
    result.Data[13] = -q.Data[2];
    result.Data[14] = q.Data[1];
    result.Data[15] = q.Data[0];
    return (result);
}

Struct_Vec3_f32 Quaternion_Rotate_Vector(Struct_Quaternion_f32 q, Struct_Vec3_f32 vector)
{
    return Mat3_Mul_Vector(Quaternion_To_Rotation_Matrix(q), vector);
}

/**
 * @brief 球面线性插值（最短弧），令 \f$ c = \hat{\mathbf{a}} \cdot \hat{\mathbf{b}} \ge 0 \f$、\f$ \Omega = \arccos(c) \f$。
 * \f[
 * \operatorname{slerp}(\hat{\mathbf{a}}, \hat{\mathbf{b}}, t) =
 * \begin{cases}
 * \dfrac{\hat{\mathbf{a}} + t(\hat{\mathbf{b}} - \hat{\mathbf{a}})}{\|\hat{\mathbf{a}} + t(\hat{\mathbf{b}} - \hat{\mathbf{a}})\|} , & c \ge 0.9995 \\
 * \dfrac{\sin\!\left((1 - t)\Omega\right)\hat{\mathbf{a}} + \sin(t\Omega)\hat{\mathbf{b}}}{\sin\Omega}, & c < 0.9995
 * \end{cases}
 * \f]
 */
Struct_Quaternion_f32 Quaternion_Slerp(Struct_Quaternion_f32 a, Struct_Quaternion_f32 b, float t)
{
    a = Quaternion_Normalize(a);
    b = Quaternion_Normalize(b);
    float dot = 0.0f;
    for (size_t i = 0; i < 4; ++i)
    {
        dot += a.Data[i] * b.Data[i];
    }
    if (dot < 0.0f)
    {
        dot = -dot;
        b = Quaternion_Scale(b, -1.0f);
    }
    if (dot >= 0.9995f)
    {
        return Quaternion_Normalize(Quaternion_Add(a, Quaternion_Scale(Quaternion_Sub(b, a), t)));
    }
    const float angle = acosf(dot);
    return Quaternion_Scale(Quaternion_Add(Quaternion_Scale(a, sinf((1.0f - t) * angle)),
                                           Quaternion_Scale(b, sinf(t * angle))),
                            1.0f / sinf(angle));
}
