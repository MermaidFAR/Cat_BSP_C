/**
 * @file alg_matrix.hpp
 * @author yssickjgd (1345578933@qq.com)
 * @brief 矩阵计算相关支持库
 * @version 0.1
 * @date 2025-08-21 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef ALG_MATRIX_H
#define ALG_MATRIX_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include <cstring>
#include <type_traits>

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief Reusable, 矩阵运算
 * @details 定长单精度实矩阵 \f$A \in \mathbb{R}^{r \times c}\f$（行主序存储：\f$A_{ij} = \mathrm{Data}[i \cdot c + j]\f$），
 * 支持线性运算、矩阵乘法、转置、迹、缩放部分选主元高斯-若尔当求逆以及向量模长、归一化与叉乘矩阵。
 * @tparam row 行数 \f$r\f$
 * @tparam column 列数 \f$c\f$
 */
template <int row, int column>
class Class_Matrix_f32
{
  public:
    // 矩阵数据区域
    float Data[row * column] = {0.0f};

    // 构造函数
    Class_Matrix_f32()
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] = 0.0f;
        }
    }

    Class_Matrix_f32(const float data[row * column])
    {
        memcpy(Data, data, sizeof(float) * row * column);
    }

    // 复制构造函数
    Class_Matrix_f32(const Class_Matrix_f32<row, column> &Matrix)
    {
        memcpy(Data, Matrix.Data, sizeof(float) * row * column);
    }

    // 移动构造函数
    Class_Matrix_f32(Class_Matrix_f32<row, column> &&Matrix) noexcept
    {
        memcpy(Data, Matrix.Data, sizeof(float) * row * column);
    }

    // 析构函数
    ~Class_Matrix_f32() = default;

    // 复制赋值函数
    Class_Matrix_f32<row, column> &operator=(const Class_Matrix_f32<row, column> &Matrix)
    {
        if (this != &Matrix)
        {
            memcpy(Data, Matrix.Data, sizeof(float) * row * column);
        }
        return (*this);
    }

    // 移动赋值函数
    Class_Matrix_f32<row, column> &operator=(Class_Matrix_f32<row, column> &&Matrix) noexcept
    {
        memcpy(Data, Matrix.Data, sizeof(float) * row * column);
        return (*this);
    }

    inline float *operator[](int Index)
    {
        return (&Data[Index * column]);
    }

    inline const float *operator[](int Index) const
    {
        return (&Data[Index * column]);
    }

    inline Class_Matrix_f32<row, column> operator+() const
    {
        return (*this);
    }

    inline Class_Matrix_f32<row, column> operator+(float Value) const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Data[i] + Value;
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator+(const Class_Matrix_f32<row, column> &Matrix) const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Data[i] + Matrix.Data[i];
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator-() const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = -Data[i];
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator-(float Value) const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Data[i] - Value;
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator-(const Class_Matrix_f32<row, column> &Matrix) const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Data[i] - Matrix.Data[i];
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator*(float Value) const
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Data[i] * Value;
        }
        return (result);
    }

    inline friend Class_Matrix_f32<row, column> operator*(float Value, const Class_Matrix_f32<row, column> &Matrix)
    {
        Class_Matrix_f32<row, column> result;
        for (int i = 0; i < row * column; i++)
        {
            result.Data[i] = Value * Matrix.Data[i];
        }
        return (result);
    }

    /**
     * @brief 矩阵乘法：\f$A \in \mathbb{R}^{r \times c},\; B \in \mathbb{R}^{c \times q} \mapsto C = A B \in \mathbb{R}^{r \times q}\f$：
     * \f[
     * C_{ij} = \sum_{k=0}^{c-1} A_{ik} B_{kj}
     * \f]
     */
    template <int tmp>
    inline Class_Matrix_f32<row, tmp> operator*(const Class_Matrix_f32<column, tmp> &Matrix) const
    {
        Class_Matrix_f32<row, tmp> result;
        for (int i = 0; i < row; i++)
        {
            for (int k = 0; k < column; k++)
            {
                float data_ik = Data[i * column + k];
                int result_index = i * tmp;
                int matrix_index = k * tmp;
                for (int j = 0; j < tmp; j++)
                {
                    result.Data[result_index + j] += data_ik * Matrix.Data[matrix_index + j];
                }
            }
        }
        return (result);
    }

    inline Class_Matrix_f32<row, column> operator/(float Value) const
    {
        Class_Matrix_f32<row, column> result = *this;
        result /= Value;
        return result;
    }

    inline bool Is_Finite() const
    {
        for (int i = 0; i < row * column; i++)
        {
            if (!isfinite(Data[i]))
            {
                return false;
            }
        }
        return true;
    }

    inline Class_Matrix_f32<row, column> &operator+=(float Value)
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] += Value;
        }
        return (*this);
    }

    inline Class_Matrix_f32<row, column> &operator+=(const Class_Matrix_f32<row, column> &Matrix)
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] += Matrix.Data[i];
        }
        return (*this);
    }

    inline Class_Matrix_f32<row, column> &operator-=(float Value)
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] -= Value;
        }
        return (*this);
    }

    inline Class_Matrix_f32<row, column> &operator-=(const Class_Matrix_f32<row, column> &Matrix)
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] -= Matrix.Data[i];
        }
        return (*this);
    }

    inline Class_Matrix_f32<row, column> &operator*=(float Value)
    {
        for (int i = 0; i < row * column; i++)
        {
            Data[i] *= Value;
        }
        return (*this);
    }

    inline Class_Matrix_f32<row, column> &operator/=(float Value)
    {
        // 除零用 NaN 显式传播；非零小数仍按实际值参与运算。
        const float divisor = Value == 0.0f ? NAN : Value;
        for (int i = 0; i < row * column; i++)
        {
            Data[i] /= divisor;
        }
        return (*this);
    }

    /**
     * @brief 逐元素近似相等比较：尺寸相同且 \f$\forall i, j,\; \lvert A_{ij} - B_{ij} \rvert \le \varepsilon\f$
     *        （\f$\varepsilon = \mathrm{Matrix\_Compare\_Epsilon}\f$）。
     */
    template <int tmp_row, int tmp_column>
    inline bool operator==(const Class_Matrix_f32<tmp_row, tmp_column> &Matrix) const
    {
        if (row == tmp_row && column == tmp_column)
        {
            for (int i = 0; i < row * column; i++)
            {
                if (!(fabsf(Data[i] - Matrix.Data[i]) <= Matrix_Compare_Epsilon))
                {
                    return (false);
                }
            }
            return (true);
        }
        else
        {
            return (false);
        }
    }

    template <int tmp_row, int tmp_column>
    inline bool operator!=(const Class_Matrix_f32<tmp_row, tmp_column> &Matrix) const
    {
        return (!(*this == Matrix));
    }

    inline Class_Matrix_f32<column, row> Get_Transpose() const;

    inline float Get_Trace() const;

    inline Class_Matrix_f32<1, column> Get_Row(int Row_Index) const;

    inline Class_Matrix_f32<row, 1> Get_Column(int Column_Index) const;

    // 方阵特有

    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_row == tmp_column, Class_Matrix_f32<tmp_row, tmp_row>> &operator*=(const Class_Matrix_f32<tmp_row, tmp_row> &Matrix)
    {
        Class_Matrix_f32<tmp_row, tmp_row> result;
        for (int i = 0; i < tmp_row; i++)
        {
            for (int k = 0; k < tmp_row; k++)
            {
                float data_ik = Data[i * tmp_row + k];
                int result_index = i * tmp_row;
                int matrix_index = k * tmp_row;
                for (int j = 0; j < tmp_row; j++)
                {
                    result.Data[result_index + j] += data_ik * Matrix.Data[matrix_index + j];
                }
            }
        }
        *this = result;
        return (*this);
    }

    // 按原始行尺度选择主元；失败返回零矩阵，调用者应检查可选的 success。
    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_row == tmp_column, Class_Matrix_f32<tmp_row, tmp_row>> Get_Inverse(bool *success = NULL) const;

    // 列向量特有

    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_column == 1, float> Get_Modulus() const;

    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_column == 1, Class_Matrix_f32<tmp_row, 1>> Get_Normalization() const;

    // 三维列向量特有

    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_row == 3 && tmp_column == 1, Class_Matrix_f32<3, 3>> Get_Cross_Matrix() const;

    // 单个元素特有

    template <int tmp_row = row, int tmp_column = column>
    inline std::enable_if_t<tmp_row == 1 && tmp_column == 1, float> Get_Single_Value() const;

  protected:
    // 初始化相关常量

    // 常量

    // 内部变量

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数
};

/* Exported variables --------------------------------------------------------*/

namespace Namespace_ALG_Matrix
{
Class_Matrix_f32<2, 1> Axis_X_2d();

Class_Matrix_f32<2, 1> Axis_Y_2d();

Class_Matrix_f32<3, 1> Axis_X_3d();

Class_Matrix_f32<3, 1> Axis_Y_3d();

Class_Matrix_f32<3, 1> Axis_Z_3d();

Class_Matrix_f32<2, 2> From_Angle(float Angle);

Class_Matrix_f32<3, 3> From_Axis_Angle(float Angle, const Class_Matrix_f32<3, 1> &Axis);

Class_Matrix_f32<3, 3> From_Euler_Angle(float Yaw, float Pitch, float Roll);

template <int row, int column>
Class_Matrix_f32<row, column> Zero();

template <int row, int column>
Class_Matrix_f32<row, column> Identity();

template <int row, int column>
Class_Matrix_f32<row, column> Constant(float Value);

template <int row>
float Operator_Dot(const Class_Matrix_f32<row, 1> &Vector_1, const Class_Matrix_f32<row, 1> &Vector_2);

Class_Matrix_f32<3, 1> Operator_Cross_3d(const Class_Matrix_f32<3, 1> &Vector_1, const Class_Matrix_f32<3, 1> &Vector_2);

float Operator_Cross_2d(const Class_Matrix_f32<2, 1> &Vector_1, const Class_Matrix_f32<2, 1> &Vector_2);
} // namespace Namespace_ALG_Matrix

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 矩阵转置, 返回转置矩阵
 * @details 元素映射 \f$(A^\top)_{ji} = A_{ij}\f$，维度由 \f$r \times c\f$ 变为 \f$c \times r\f$。
 *
 * @tparam row 行数
 * @tparam column 列数
 * @return Class_Matrix_f32<column, row> 转置矩阵
 */
template <int row, int column>
inline Class_Matrix_f32<column, row> Class_Matrix_f32<row, column>::Get_Transpose() const
{
    Class_Matrix_f32<column, row> result;

    for (int i = 0; i < row; i++)
    {
        for (int j = 0; j < column; j++)
        {
            result[j][i] = Data[i * column + j];
        }
    }

    return (result);
}

/**
 * @brief 矩阵迹, 返回矩阵对角线元素之和
 * @details
 * \f[
 * \mathrm{tr}(A) = \sum_{i=0}^{\min(r, c)-1} A_{ii}
 * \f]
 *
 * @tparam row 行数
 * @tparam column 列数
 * @return float 矩阵迹
 */
template <int row, int column>
inline float Class_Matrix_f32<row, column>::Get_Trace() const
{
    float result = 0.0f;
    for (int i = 0; i < fmin(row, column); i++)
    {
        result += Data[i * column + i];
    }
    return (result);
}

/**
 * @brief 获取矩阵的某一行
 *
 * @tparam row 行数
 * @tparam column 列数
 * @param Row_Index 行索引
 * @return Class_Matrix_f32<row, 1> 行向量
 */
template <int row, int column>
inline Class_Matrix_f32<1, column> Class_Matrix_f32<row, column>::Get_Row(int Row_Index) const
{
    Class_Matrix_f32<1, column> result;

    memcpy(result.Data, &Data[Row_Index * column], sizeof(float) * column);

    return (result);
}

/**
 * @brief 获取矩阵的某一列
 *
 * @tparam row 行数
 * @tparam column 列数
 * @param Column_Index 列索引
 * @return Class_Matrix_f32<1, column> 列向量
 */
template <int row, int column>
inline Class_Matrix_f32<row, 1> Class_Matrix_f32<row, column>::Get_Column(int Column_Index) const
{
    Class_Matrix_f32<row, 1> result;

    for (int i = 0; i < row; i++)
    {
        result.Data[i] = Data[i * column + Column_Index];
    }

    return (result);
}

/**
 * @brief 获取矩阵的逆矩阵
 * @details 对增广矩阵执行带缩放部分选主元的高斯-若尔当消元：
 * \f[
 * \bigl[A \;\big|\; I_n\bigr] \longrightarrow \bigl[I_n \;\big|\; A^{-1}\bigr]
 * \f]
 * 设初始行尺度 \f$s_i = \max_{0 \le j < n} \lvert A_{ij} \rvert\f$；第 \f$i\f$ 步选取主元行
 * \f[
 * p = \arg\max_{i \le j < n} \frac{\lvert M_{ji} \rvert}{s_j}
 * \f]
 * 若 \f$\frac{\lvert M_{pi} \rvert}{s_p} \le \varepsilon\f$ 则判定奇异失败；
 * 否则交换第 \f$i, p\f$ 行并按主元归一化后，对其余各行 \f$j \ne i\f$ 执行行消元
 * \f$M_j \leftarrow M_j - M_{ji} M_i\f$。
 *
 * @tparam row 行数
 * @tparam column 列数
 * @tparam tmp_row 行数
 * @tparam tmp_column 列数
 * @param[out] success 成功为true, 失败为false; 传NULL时不写回状态
 * @return Class_Matrix_f32<tmp_row, tmp_column> 逆矩阵, 数值失败时返回零矩阵
 * @note 使用缩放部分选主元：主元绝对值除以其原始行最大绝对值，比例不大于
 *       Matrix_Compare_Epsilon 时失败；该判据支持整体及独立行缩放，不是条件数估计。
 *       输入、消元中间值和结果须有限；零行或无法用 float 完成的求逆过程也失败。
 *       Matrix_Compare_Epsilon 须有限且非负；仅本函数将其作为无量纲主元阈值。
 *       零矩阵是求逆失败的占位结果; 需要区分失败时应传入__Success。
 */
template <int row, int column>
template <int tmp_row, int tmp_column>
inline std::enable_if_t<tmp_row == tmp_column, Class_Matrix_f32<tmp_row, tmp_row>> Class_Matrix_f32<row, column>::Get_Inverse(bool *success) const
{
    if (success != NULL)
    {
        *success = false;
    }

    const double compare_epsilon = Matrix_Compare_Epsilon;
    if (!isfinite(compare_epsilon) || compare_epsilon < 0.0)
    {
        return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
    }

    // 扩展矩阵 [A|I]
    Class_Matrix_f32<tmp_row, 2 * tmp_row> extended_matrix = Namespace_ALG_Matrix::Zero<tmp_row, 2 * tmp_row>();
    float row_scale[tmp_row] = {0.0f};

    // 扩展矩阵初始化
    for (int i = 0; i < tmp_row; i++)
    {
        // 矩阵A部分
        for (int j = 0; j < tmp_row; j++)
        {
            const float value = Data[i * tmp_row + j];
            if (!isfinite(value))
            {
                return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
            }
            extended_matrix[i][j] = value;
            const float absolute_value = fabsf(value);
            if (absolute_value > row_scale[i])
            {
                row_scale[i] = absolute_value;
            }
        }
        if (row_scale[i] == 0.0f)
        {
            return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
        }
        // 单位矩阵部分
        extended_matrix[i][i + tmp_row] = 1.0f;
    }

    // 高斯消元法；以 double 比较比例，避免 float 除法及阈值乘尺度溢出/下溢。
    for (int i = 0; i < tmp_row; i++)
    {
        double max_ratio = fabs((double) extended_matrix[i][i]) / (double) row_scale[i];
        int max_index = i;
        for (int j = i + 1; j < tmp_row; j++)
        {
            const double ratio = fabs((double) extended_matrix[j][i]) / (double) row_scale[j];
            if (ratio > max_ratio)
            {
                max_ratio = ratio;
                max_index = j;
            }
        }
        // 相对于原始行尺度过小的主元不能可靠求逆。
        if (!isfinite(max_ratio) || max_ratio <= compare_epsilon)
        {
            return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
        }
        // 交换行, 将第i行与主元所在行交换
        if (max_index != i)
        {
            for (int j = 0; j < 2 * tmp_row; j++)
            {
                const float tmp_value = extended_matrix[i][j];
                extended_matrix[i][j] = extended_matrix[max_index][j];
                extended_matrix[max_index][j] = tmp_value;
            }
            const float tmp_scale = row_scale[i];
            row_scale[i] = row_scale[max_index];
            row_scale[max_index] = tmp_scale;
        }

        // 直接除以主元，避免先计算其 float 倒数造成额外溢出或下溢。
        const float pivot = extended_matrix[i][i];
        for (int j = 0; j < 2 * tmp_row; j++)
        {
            const float value = extended_matrix.Data[i * 2 * tmp_row + j] / pivot;
            if (!isfinite(value))
            {
                return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
            }
            extended_matrix.Data[i * 2 * tmp_row + j] = value;
        }

        // 消元
        for (int j = 0; j < tmp_row; j++)
        {
            // 遍历每一行进行消元, 如果是主元行, 则跳过
            if (j != i)
            {
                float factor = extended_matrix[j][i];
                float tmp_data[2 * tmp_row];
                // 计算消元行
                for (int k = 0; k < 2 * tmp_row; k++)
                {
                    tmp_data[k] = -factor * extended_matrix.Data[i * 2 * tmp_row + k];
                    if (!isfinite(tmp_data[k]))
                    {
                        return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
                    }
                }
                // 将消元行与当前行相加
                for (int k = 0; k < 2 * tmp_row; k++)
                {
                    const float value = extended_matrix.Data[j * 2 * tmp_row + k] + tmp_data[k];
                    if (!isfinite(value))
                    {
                        return (Namespace_ALG_Matrix::Zero<tmp_row, tmp_row>());
                    }
                    extended_matrix.Data[j * 2 * tmp_row + k] = value;
                }
            }
        }
    }

    // 高斯消元法完成, 接下来是提取逆矩阵部分
    Class_Matrix_f32<tmp_row, tmp_row> result;

    for (int i = 0; i < tmp_row; i++)
    {
        memcpy(&result.Data[i * tmp_row], &extended_matrix.Data[i * 2 * tmp_row + tmp_row], sizeof(float) * tmp_row);
    }

    if (success != NULL)
    {
        *success = true;
    }

    return (result);
}

/**
 * @brief 获取向量的模长
 * @details 欧几里得 \f$\ell_2\f$ 范数：
 * \f[
 * \lVert \mathbf{v} \rVert_2 = \sqrt{\sum_{i=0}^{r-1} v_i^2}
 * \f]
 *
 * @tparam row 行数
 * @tparam column 列数
 * @tparam tmp_row 行数
 * @tparam tmp_column 列数
 * @return Class_Matrix_f32<tmp_row, tmp_column> 模长
 */
template <int row, int column>
template <int tmp_row, int tmp_column>
inline std::enable_if_t<tmp_column == 1, float> Class_Matrix_f32<row, column>::Get_Modulus() const
{
    float norm = 0.0f;
    for (int i = 0; i < tmp_row; i++)
    {
        norm += Data[i] * Data[i];
    }
    norm = sqrtf(norm);
    return (norm);
}

/**
 * @brief 获取向量的归一化结果
 * @details
 * \f[
 * \hat{\mathbf{v}} = \frac{\mathbf{v}}{\lVert \mathbf{v} \rVert_2}
 * \f]
 *
 * @tparam row 行数
 * @tparam column 列数
 * @tparam tmp_row 行数
 * @tparam tmp_column 列数
 * @return Class_Matrix_f32<tmp_row, tmp_column> 归一化结果
 */
template <int row, int column>
template <int tmp_row, int tmp_column>
inline std::enable_if_t<tmp_column == 1, Class_Matrix_f32<tmp_row, 1>> Class_Matrix_f32<row, column>::Get_Normalization() const
{
    Class_Matrix_f32<tmp_row, 1> result;

    float norm = 0.0f;
    for (int i = 0; i < tmp_row; i++)
    {
        norm += Data[i] * Data[i];
    }
    norm = 1.0f / sqrtf(norm);
    for (int i = 0; i < tmp_row; i++)
    {
        result.Data[i] = Data[i] * norm;
    }
    return (result);
}

/**
 * @brief 获取三维列向量的叉乘矩阵
 * @details 反对称矩阵 \f$[\mathbf{v}]_\times\f$，满足 \f$[\mathbf{v}]_\times \mathbf{u} = \mathbf{v} \times \mathbf{u}\f$：
 * \f[
 * [\mathbf{v}]_\times = \begin{bmatrix}
 * 0 & -v_z & v_y \\
 * v_z & 0 & -v_x \\
 * -v_y & v_x & 0
 * \end{bmatrix}
 * \f]
 *
 * @tparam row 行数
 * @tparam column 列数
 * @tparam tmp_row 行数
 * @tparam tmp_column 列数
 * @return Class_Matrix_f32<tmp_row, tmp_column> 叉乘矩阵
 */
template <int row, int column>
template <int tmp_row, int tmp_column>
inline std::enable_if_t<tmp_row == 3 && tmp_column == 1, Class_Matrix_f32<3, 3>> Class_Matrix_f32<row, column>::Get_Cross_Matrix() const
{
    Class_Matrix_f32<3, 3> result;
    result.Data[0] = 0.0f;
    result.Data[1] = -Data[2];
    result.Data[2] = Data[1];
    result.Data[3] = Data[2];
    result.Data[4] = 0.0f;
    result.Data[5] = -Data[0];
    result.Data[6] = -Data[1];
    result.Data[7] = Data[0];
    result.Data[8] = 0.0f;
    return (result);
}

/**
 * @brief 获取单个元素的值
 *
 * @tparam row 行数
 * @tparam column 列数
 * @tparam tmp_row 行数
 * @tparam tmp_column 列数
 * @return float 元素值
 */
template <int row, int column>
template <int tmp_row, int tmp_column>
inline std::enable_if_t<tmp_row == 1 && tmp_column == 1, float> Class_Matrix_f32<row, column>::Get_Single_Value() const
{
    return (Data[0]);
}

/**
 * @brief 获取对应尺寸的零矩阵
 *
 * @tparam row 行数
 * @tparam column 列数
 * @return Class_Matrix_f32<row, column> 零矩阵
 */
template <int row, int column>
Class_Matrix_f32<row, column> Namespace_ALG_Matrix::Zero()
{
    Class_Matrix_f32<row, column> result;
    return (result);
}

/**
 * @brief 获取对应尺寸的单位矩阵
 *
 * @tparam row 行数
 * @tparam column 列数
 * @return Class_Matrix_f32<row, column> 单位矩阵
 */
template <int row, int column>
Class_Matrix_f32<row, column> Namespace_ALG_Matrix::Identity()
{
    Class_Matrix_f32<row, column> result;
    int min_dimension = (row < column) ? row : column;
    for (int i = 0; i < min_dimension; i++)
    {
        result[i][i] = 1.0f;
    }
    return (result);
}

/** * @brief 获取对应尺寸的常量矩阵
 *
 * @tparam row 行数
 * @tparam column 列数
 * @return Class_Matrix_f32<row, column> 常量矩阵
 */
template <int row, int column>
Class_Matrix_f32<row, column> Namespace_ALG_Matrix::Constant(float Value)
{
    Class_Matrix_f32<row, column> result;
    for (int i = 0; i < row; i++)
    {
        for (int j = 0; j < column; j++)
        {
            result[i][j] = Value;
        }
    }
    return (result);
}

/**
 * @brief 计算两个列向量的点乘
 * @details
 * \f[
 * \mathbf{u} \cdot \mathbf{v} = \mathbf{u}^\top \mathbf{v} = \sum_{i=0}^{r-1} u_i v_i
 * \f]
 *
 * @tparam row 向量行数
 * @param Vector_1 向量1
 * @param Vector_2 向量2
 * @return Class_Matrix_f32<1, 1> 点乘结果
 */
template <int row>
float Namespace_ALG_Matrix::Operator_Dot(const Class_Matrix_f32<row, 1> &Vector_1, const Class_Matrix_f32<row, 1> &Vector_2)
{
    float result = 0.0f;
    for (int i = 0; i < row; i++)
    {
        result += Vector_1[i][0] * Vector_2[i][0];
    }
    return (result);
}

/**
 * @brief 获取2D空间的X轴单位向量
 *
 */
inline Class_Matrix_f32<2, 1> Namespace_ALG_Matrix::Axis_X_2d()
{
    Class_Matrix_f32<2, 1> result;
    result[0][0] = 1.0f;
    result[1][0] = 0.0f;
    return (result);
}

/**
 * @brief 获取2D空间的Y轴单位向量
 *
 */
inline Class_Matrix_f32<2, 1> Namespace_ALG_Matrix::Axis_Y_2d()
{
    Class_Matrix_f32<2, 1> result;
    result[0][0] = 0.0f;
    result[1][0] = 1.0f;
    return (result);
}

/**
 * @brief 获取X轴单位向量
 *
 */
inline Class_Matrix_f32<3, 1> Namespace_ALG_Matrix::Axis_X_3d()
{
    Class_Matrix_f32<3, 1> result;
    result[0][0] = 1.0f;
    result[1][0] = 0.0f;
    result[2][0] = 0.0f;
    return (result);
}

/**
 * @brief 获取Y轴单位向量
 *
 */
inline Class_Matrix_f32<3, 1> Namespace_ALG_Matrix::Axis_Y_3d()
{
    Class_Matrix_f32<3, 1> result;
    result[0][0] = 0.0f;
    result[1][0] = 1.0f;
    result[2][0] = 0.0f;
    return (result);
}

/**
 * @brief 获取Z轴单位向量
 *
 */
inline Class_Matrix_f32<3, 1> Namespace_ALG_Matrix::Axis_Z_3d()
{
    Class_Matrix_f32<3, 1> result;
    result[0][0] = 0.0f;
    result[1][0] = 0.0f;
    result[2][0] = 1.0f;
    return (result);
}

/**
 * @brief 获取二维空间的旋转矩阵
 * @details 逆时针旋转 \f$\theta\f$：
 * \f[
 * R(\theta) = \begin{bmatrix}
 * \cos\theta & -\sin\theta \\
 * \sin\theta & \cos\theta
 * \end{bmatrix}
 * \f]
 *
 * @param Angle 旋转角度, 单位弧度
 * @return Class_Matrix_f32<2, 2> 旋转矩阵
 */
inline Class_Matrix_f32<2, 2> Namespace_ALG_Matrix::From_Angle(float Angle)
{
    Class_Matrix_f32<2, 2> result;
    float tmp_cos, tmp_sin;
    tmp_cos = cosf(Angle);
    tmp_sin = sinf(Angle);
    result[0][0] = tmp_cos;
    result[0][1] = -tmp_sin;
    result[1][0] = tmp_sin;
    result[1][1] = tmp_cos;
    return (result);
}

/**
 * @brief 获取三维空间的旋转矩阵
 * @details 绕单位轴 \f$\mathbf{k} = [k_x, k_y, k_z]^\top\f$ 旋转角度 \f$\theta\f$ 的 Rodrigues 公式：
 * \f[
 * R(\mathbf{k}, \theta) = I_3\cos\theta + (1 - \cos\theta)\mathbf{k}\mathbf{k}^\top + \sin\theta\,[\mathbf{k}]_\times
 * \f]
 *
 * @param Angle 旋转角度, 单位弧度
 * @param Axis 旋转轴, 单位向量
 * @return Class_Matrix_f32<3, 3> 旋转矩阵
 */
inline Class_Matrix_f32<3, 3> Namespace_ALG_Matrix::From_Axis_Angle(float Angle, const Class_Matrix_f32<3, 1> &Axis)
{
    Class_Matrix_f32<3, 3> result;
    float tmp_cos, tmp_sin;
    tmp_cos = cosf(Angle);
    tmp_sin = sinf(Angle);
    result[0][0] = tmp_cos + Axis[0][0] * Axis[0][0] * (1.0f - tmp_cos);
    result[0][1] = Axis[0][0] * Axis[1][0] * (1.0f - tmp_cos) - Axis[2][0] * tmp_sin;
    result[0][2] = Axis[0][0] * Axis[2][0] * (1.0f - tmp_cos) + Axis[1][0] * tmp_sin;
    result[1][0] = Axis[1][0] * Axis[0][0] * (1.0f - tmp_cos) + Axis[2][0] * tmp_sin;
    result[1][1] = tmp_cos + Axis[1][0] * Axis[1][0] * (1.0f - tmp_cos);
    result[1][2] = Axis[1][0] * Axis[2][0] * (1.0f - tmp_cos) - Axis[0][0] * tmp_sin;
    result[2][0] = Axis[2][0] * Axis[0][0] * (1.0f - tmp_cos) - Axis[1][0] * tmp_sin;
    result[2][1] = Axis[2][0] * Axis[1][0] * (1.0f - tmp_cos) + Axis[0][0] * tmp_sin;
    result[2][2] = tmp_cos + Axis[2][0] * Axis[2][0] * (1.0f - tmp_cos);
    return (result);
}

/**
 * @brief 获取三维空间的旋转矩阵
 * @details 内旋 Z-Y-X（外旋 X-Y-Z）Tait-Bryan 欧拉角 \f$(\psi, \theta, \phi) = (\mathrm{Yaw}, \mathrm{Pitch}, \mathrm{Roll})\f$：
 * \f[
 * R = R_z(\psi) R_y(\theta) R_x(\phi) = \begin{bmatrix}
 * c_\psi c_\theta & c_\psi s_\theta s_\phi - s_\psi c_\phi & c_\psi s_\theta c_\phi + s_\psi s_\phi \\
 * s_\psi c_\theta & s_\psi s_\theta s_\phi + c_\psi c_\phi & s_\psi s_\theta c_\phi - c_\psi s_\phi \\
 * -s_\theta & c_\theta s_\phi & c_\theta c_\phi
 * \end{bmatrix}
 * \f]
 *
 * @param Yaw 偏航角, 单位弧度
 * @param Pitch 俯仰角, 单位弧度
 * @param Roll 横滚角, 单位弧度
 * @return Class_Matrix_f32<3, 3> 旋转矩阵
 */
inline Class_Matrix_f32<3, 3> Namespace_ALG_Matrix::From_Euler_Angle(float Yaw, float Pitch, float Roll)
{
    Class_Matrix_f32<3, 3> result;
    float cy = cosf(Yaw);
    float sy = sinf(Yaw);
    float cp = cosf(Pitch);
    float sp = sinf(Pitch);
    float cr = cosf(Roll);
    float sr = sinf(Roll);

    result[0][0] = cy * cp;
    result[0][1] = cy * sp * sr - sy * cr;
    result[0][2] = cy * sp * cr + sy * sr;

    result[1][0] = sy * cp;
    result[1][1] = sy * sp * sr + cy * cr;
    result[1][2] = sy * sp * cr - cy * sr;

    result[2][0] = -sp;
    result[2][1] = cp * sr;
    result[2][2] = cp * cr;

    return (result);
}

/**
 * @brief 计算两个三维列向量的叉乘
 * @details
 * \f[
 * \mathbf{u} \times \mathbf{v} = \begin{bmatrix}
 * u_y v_z - u_z v_y \\
 * u_z v_x - u_x v_z \\
 * u_x v_y - u_y v_x
 * \end{bmatrix}
 * \f]
 *
 * @param Vector_1 向量1
 * @param Vector_2 向量2
 * @return Class_Matrix_f32<3, 1> 叉乘结果
 */
inline Class_Matrix_f32<3, 1> Namespace_ALG_Matrix::Operator_Cross_3d(const Class_Matrix_f32<3, 1> &Vector_1, const Class_Matrix_f32<3, 1> &Vector_2)
{
    Class_Matrix_f32<3, 1> result;
    result[0][0] = Vector_1[1][0] * Vector_2[2][0] - Vector_1[2][0] * Vector_2[1][0];
    result[1][0] = Vector_1[2][0] * Vector_2[0][0] - Vector_1[0][0] * Vector_2[2][0];
    result[2][0] = Vector_1[0][0] * Vector_2[1][0] - Vector_1[1][0] * Vector_2[0][0];
    return (result);
}

/**
 * @brief 计算两个二维列向量的叉乘
 * @details 返回二维有向面积（标量外积）：
 * \f[
 * \mathbf{u} \times \mathbf{v} = u_x v_y - u_y v_x
 * \f]
 *
 * @param Vector_1 向量1
 * @param Vector_2 向量2
 * @return float 叉乘结果
 */
inline float Namespace_ALG_Matrix::Operator_Cross_2d(const Class_Matrix_f32<2, 1> &Vector_1, const Class_Matrix_f32<2, 1> &Vector_2)
{
    float result;
    result = Vector_1[0][0] * Vector_2[1][0] - Vector_1[1][0] * Vector_2[0][0];
    return (result);
}


#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
