/**
 * @file alg_fuzzy.c
 * @author zzm
 * @brief 双输入零阶Sugeno模糊推理
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_fuzzy.h"
#include "alg_basic.h"

static bool Fuzzy_Sugeno_Check_Nodes(const float *nodes, uint16_t count);
static uint16_t Fuzzy_Sugeno_Find_Interval(const float *nodes, uint16_t count, float input, float *ratio);

/**
 * @brief 绑定严格递增的节点及完整规则表, 不复制数组、不分配内存
 * @return 配置有效时返回true; 失败保留原配置
 */
bool Fuzzy_Sugeno_Init(Struct_Fuzzy_Sugeno *self, const Struct_Fuzzy_Sugeno_Config *config)
{
    if (config == NULL || config->Rule_Table == NULL || config->Output_Count == 0 ||
        !Fuzzy_Sugeno_Check_Nodes(config->Input_1_Nodes, config->Input_1_Count) ||
        !Fuzzy_Sugeno_Check_Nodes(config->Input_2_Nodes, config->Input_2_Count))
    {
        return (false);
    }

    uint64_t length = (uint64_t) config->Input_1_Count * config->Input_2_Count * config->Output_Count;
    if (length != config->Rule_Table_Length)
    {
        return (false);
    }
    for (uint32_t i = 0; i < config->Rule_Table_Length; i++)
    {
        if (Basic_Math_Is_Invalid_Float(config->Rule_Table[i]))
        {
            return (false);
        }
    }

    self->Config = *config;
    return (true);
}

/**
 * @brief 对两个输入执行一次推理
 * @details 在激活单元 \f$ [x_i, x_{i+1}] \times [y_j, y_{j+1}] \f$ 上以比例 \f$ (\alpha_1, \alpha_2) \in [0, 1]^2 \f$
 * 对四角规则后件做双线性加权：
 * \f[
 * \begin{aligned}
 * l_m &= (1 - \alpha_1) R_{i,j,m} + \alpha_1 R_{i+1,j,m} \\
 * h_m &= (1 - \alpha_1) R_{i,j+1,m} + \alpha_1 R_{i+1,j+1,m} \\
 * \mathrm{out}_m &= (1 - \alpha_2) l_m + \alpha_2 h_m
 * \end{aligned}
 * \f]
 * @param out 调用方提供的Output_Count个float, 不得与节点或规则表重叠
 * @return 未初始化、输出指针为空或输入无效时返回false且不写输出
 */
bool Fuzzy_Sugeno_Calculate(const Struct_Fuzzy_Sugeno *self, float input_1, float input_2, float *out)
{
    if (self->Config.Rule_Table == NULL || out == NULL || Basic_Math_Is_Invalid_Float(input_1) ||
        Basic_Math_Is_Invalid_Float(input_2))
    {
        return (false);
    }

    float ratio_1;
    float ratio_2;
    uint16_t index_1 =
        Fuzzy_Sugeno_Find_Interval(self->Config.Input_1_Nodes, self->Config.Input_1_Count, input_1, &ratio_1);
    uint16_t index_2 =
        Fuzzy_Sugeno_Find_Interval(self->Config.Input_2_Nodes, self->Config.Input_2_Count, input_2, &ratio_2);
    uint32_t offset = ((uint32_t) index_1 * self->Config.Input_2_Count + index_2) * self->Config.Output_Count;
    uint32_t stride = (uint32_t) self->Config.Input_2_Count * self->Config.Output_Count;
    const float *rule_00 = self->Config.Rule_Table + offset;
    const float *rule_01 = rule_00 + self->Config.Output_Count;
    const float *rule_10 = rule_00 + stride;
    const float *rule_11 = rule_10 + self->Config.Output_Count;

    for (uint16_t i = 0; i < self->Config.Output_Count; i++)
    {
        float low = (1.0f - ratio_1) * rule_00[i] + ratio_1 * rule_10[i];
        float high = (1.0f - ratio_1) * rule_01[i] + ratio_1 * rule_11[i];
        out[i] = (1.0f - ratio_2) * low + ratio_2 * high;
    }
    return (true);
}

static bool Fuzzy_Sugeno_Check_Nodes(const float *nodes, uint16_t count)
{
    if (nodes == NULL || count < 2)
    {
        return (false);
    }
    for (uint16_t i = 0; i < count; i++)
    {
        if (Basic_Math_Is_Invalid_Float(nodes[i]))
        {
            return (false);
        }
        if (i > 0)
        {
            float width = nodes[i] - nodes[i - 1];
            if (Basic_Math_Is_Invalid_Float(width) || width <= 0.0f)
            {
                return (false);
            }
        }
    }
    return (true);
}

/**
 * @brief 二分定位输入所在节点区间 \f$ [x_i, x_{i+1}] \f$ 并计算三角/肩形隶属比例。
 * \f[
 * (i, \alpha) =
 * \begin{cases}
 * (0,\; 0), & u \le x_0 \\
 * (N - 2,\; 1), & u \ge x_{N-1} \\
 * \left(i,\; \dfrac{u - x_i}{x_{i+1} - x_i}\right), & x_i \le u < x_{i+1}
 * \end{cases}
 * \f]
 */
static uint16_t Fuzzy_Sugeno_Find_Interval(const float *nodes, uint16_t count, float input, float *ratio)
{
    if (input <= nodes[0])
    {
        *ratio = 0.0f;
        return (0);
    }
    if (input >= nodes[count - 1])
    {
        *ratio = 1.0f;
        return (count - 2);
    }

    uint16_t low = 0;
    uint16_t high = count - 1;
    while (high - low > 1)
    {
        uint16_t mid = low + (high - low) / 2;
        if (input < nodes[mid])
        {
            high = mid;
        }
        else
        {
            low = mid;
        }
    }
    *ratio = (input - nodes[low]) / (nodes[high] - nodes[low]);
    return (low);
}

uint16_t Fuzzy_Sugeno_Get_Output_Count(const Struct_Fuzzy_Sugeno *self)
{
    return (self->Config.Output_Count);
}
