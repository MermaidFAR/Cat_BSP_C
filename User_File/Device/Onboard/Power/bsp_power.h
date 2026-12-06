/**
 * @file bsp_power.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载电源, 包含两个24V和一个5V输出
 * @version 0.1
 * @date 2025-08-15 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_POWER_H
#define BSP_POWER_H

/* Includes ------------------------------------------------------------------*/

#include "bsp_adc.h"
#include "gpio.h"
#include "stm32h7xx_hal.h"
#include "sys_critical.h"
#include "sys_timestamp.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct Struct_Power
    {
        Struct_ADC_Manage_Object *ADC_Manage_Object;
        uint16_t ADC_Buffer_Offset;
    } Struct_Power;

    extern Struct_Power BSP_Power;

    bool Power_Is_Initialized(const Struct_Power *self);
    float Power_Get_Power_Voltage(const Struct_Power *self);
    void Power_Set_DC24_0(Struct_Power *self, bool status);
    void Power_Set_DC24_1(Struct_Power *self, bool status);
    void Power_Set_DC5(Struct_Power *self, bool status);
    /* Default rail state is off; board startup explicitly enables its three rails. */
    void Power_Init(Struct_Power *self);
    void Power_Init_Outputs(Struct_Power *self, bool dc24_0_status, bool dc24_1_status, bool dc5_status);
    bool Power_Get_Voltage_Sample(const Struct_Power *self, float *voltage, uint64_t *sample_timestamp_us);

#ifdef __cplusplus
}
#endif

#endif
