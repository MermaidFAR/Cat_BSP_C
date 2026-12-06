/**
 * @file bsp_key.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载按键
 * @version 0.1
 * @date 2025-08-15 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_KEY_H
#define BSP_KEY_H

/* Includes ------------------------------------------------------------------*/

#include "gpio.h"
#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Exported types ------------------------------------------------------------*/

    /**
     * @brief 按键状态
     *
     */
    typedef enum Enum_BSP_Key_Status
    {
        BSP_KEY_STATUS_FREE = 0,
        BSP_KEY_STATUS_TRIG_FREE_PRESSED,
        BSP_KEY_STATUS_TRIG_PRESSED_FREE,
        BSP_KEY_STATUS_PRESSED,
    } Enum_BSP_Key_Status;

    typedef struct Struct_Key
    {
        GPIO_PinState Pre_GPIO_State;
        GPIO_PinState Now_GPIO_State;
        Enum_BSP_Key_Status Key_Status;
    } Struct_Key;

    extern Struct_Key BSP_Key;

    Enum_BSP_Key_Status Key_Get_Key_Status(const Struct_Key *self);
    void Key_Init(Struct_Key *self);
    void Key_TIM_1ms_Process_PeriodElapsedCallback(Struct_Key *self);
    void Key_TIM_50ms_Read_PeriodElapsedCallback(Struct_Key *self);
    void Key_Default(Struct_Key *self);
    void BSP_Key_TIM_1ms_Process_PeriodElapsedCallback(void);
    void BSP_Key_TIM_50ms_Process_PeriodElapsedCallback(void);

#ifdef __cplusplus
}
#endif

#endif
