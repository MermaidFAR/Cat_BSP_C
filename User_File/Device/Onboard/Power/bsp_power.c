/**
 * @file bsp_power.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载电源, 包含两个24V和一个5V输出
 * @version 0.1
 * @date 2025-08-15 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_power.h"

/* Private variables ---------------------------------------------------------*/

Struct_Power BSP_Power;

bool Power_Is_Initialized(const Struct_Power *self)
{
    return self->ADC_Manage_Object != NULL && self->ADC_Manage_Object->ADC_Handler != NULL;
}

/**
 * @brief 获取电源电压
 *
 * @return float 电源电压, 单位V
 */
float Power_Get_Power_Voltage(const Struct_Power *self)
{
    float voltage;
    Power_Get_Voltage_Sample(self, &voltage, NULL);
    return voltage;
}

/**
 * @brief 设置DC24V_0输出
 *
 * @param status 为 true 时启用输出，为 false 时关闭输出。
 */
void Power_Set_DC24_0(Struct_Power *self, bool status)
{
    (void) self;
    HAL_GPIO_WritePin(DC24_0__OUTPUT_GPIO_Port, DC24_0__OUTPUT_Pin, status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 设置DC24V_1输出
 *
 * @param status 为 true 时启用输出，为 false 时关闭输出。
 */
void Power_Set_DC24_1(Struct_Power *self, bool status)
{
    (void) self;
    HAL_GPIO_WritePin(DC24_1__OUTPUT_GPIO_Port, DC24_1__OUTPUT_Pin, status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 设置DC5V输出
 *
 * @param status 为 true 时启用输出，为 false 时关闭输出。
 */
void Power_Set_DC5(Struct_Power *self, bool status)
{
    (void) self;
    HAL_GPIO_WritePin(DC5__OUTPUT_GPIO_Port, DC5__OUTPUT_Pin, status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 初始化电源
 *
 * @param dc24_0_status 是否启用 DC24V_0 输出
 * @param dc24_1_status 是否启用 DC24V_1 输出
 * @param dc5_status 是否启用 DC5V 输出
 */
void Power_Init_Outputs(Struct_Power *self, bool dc24_0_status, bool dc24_1_status, bool dc5_status)
{
    self->ADC_Manage_Object = &ADC1_Manage_Object;

    Power_Set_DC24_0(self, dc24_0_status);
    Power_Set_DC24_1(self, dc24_1_status);
    Power_Set_DC5(self, dc5_status);
}

bool Power_Get_Voltage_Sample(const Struct_Power *self, float *voltage, uint64_t *sample_timestamp_us)
{
    if (voltage == NULL)
    {
        return false;
    }

    uint16_t adc_value = 0U;
    uint64_t timestamp_us = 0U;
    const uint32_t primask = SYS_Enter_Critical();
    const Struct_ADC_Manage_Object *adc = self->ADC_Manage_Object;
    const bool valid = adc != NULL && adc->ADC_Handler != NULL && adc->Sample_Valid &&
                       HAL_ADC_GetError(adc->ADC_Handler) == HAL_ADC_ERROR_NONE &&
                       __HAL_ADC_GET_FLAG(adc->ADC_Handler, ADC_FLAG_OVR) == RESET &&
                       SYS_Timestamp_Get_Microsecond() - adc->Sample_Timestamp <= 100000U;
    if (valid)
    {
        adc_value = adc->ADC_Data[self->ADC_Buffer_Offset];
        timestamp_us = adc->Sample_Timestamp;
    }
    SYS_Exit_Critical(primask);

    // 16 位采样，参考电压 3.3 V，分压比例 11:1。
    *voltage = ((float) adc_value / 65536.0f) * 3.3f * 11.0f;
    if (sample_timestamp_us != NULL)
    {
        *sample_timestamp_us = timestamp_us;
    }
    return valid;
}

void Power_Init(Struct_Power *self)
{
    Power_Init_Outputs(self, false, false, false);
}
