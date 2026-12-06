/**
 * @file bsp_key.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载按键
 * @version 0.1
 * @date 2025-08-15 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_key.h"

/* Private variables ---------------------------------------------------------*/

Struct_Key BSP_Key;

#define KEY_FREE_STATE GPIO_PIN_SET

/**
 * @brief 获取按键状态
 *
 * @return Enum_BSP_Key_Status 按键状态
 */
Enum_BSP_Key_Status Key_Get_Key_Status(const Struct_Key *self)
{
    return (self->Key_Status);
}

/**
 * @brief 初始化按键，同步当前硬件电平避免上电误触发边沿事件
 */
void Key_Init(Struct_Key *self)
{
    const GPIO_PinState initial_state = HAL_GPIO_ReadPin(KEY__INPUT_GPIO_Port, KEY__INPUT_Pin);
    self->Pre_GPIO_State = initial_state;
    self->Now_GPIO_State = initial_state;
    self->Key_Status = (initial_state == KEY_FREE_STATE) ? BSP_KEY_STATUS_FREE : BSP_KEY_STATUS_PRESSED;
}

/**
 * @brief TIM定时器中断处理按键状态
 *
 */
void Key_TIM_1ms_Process_PeriodElapsedCallback(Struct_Key *self)
{
    if (self->Pre_GPIO_State == KEY_FREE_STATE)
    {
        if (self->Now_GPIO_State == KEY_FREE_STATE)
        {
            self->Key_Status = BSP_KEY_STATUS_FREE;
        }
        else
        {
            self->Key_Status = BSP_KEY_STATUS_TRIG_FREE_PRESSED;
        }
    }
    else
    {
        if (self->Now_GPIO_State == KEY_FREE_STATE)
        {
            self->Key_Status = BSP_KEY_STATUS_TRIG_PRESSED_FREE;
        }
        else
        {
            self->Key_Status = BSP_KEY_STATUS_PRESSED;
        }
    }

    self->Pre_GPIO_State = self->Now_GPIO_State;
}

/**
 * @brief TIM定时器中断读取按键状态
 *
 */
void Key_TIM_50ms_Read_PeriodElapsedCallback(Struct_Key *self)
{
    self->Now_GPIO_State = HAL_GPIO_ReadPin(KEY__INPUT_GPIO_Port, KEY__INPUT_Pin);
}

void Key_Default(Struct_Key *self)
{
    *self = (Struct_Key){.Pre_GPIO_State = KEY_FREE_STATE, .Now_GPIO_State = KEY_FREE_STATE};
}

void BSP_Key_TIM_1ms_Process_PeriodElapsedCallback(void)
{
    Key_TIM_1ms_Process_PeriodElapsedCallback(&BSP_Key);
}

void BSP_Key_TIM_50ms_Process_PeriodElapsedCallback(void)
{
    Key_TIM_50ms_Read_PeriodElapsedCallback(&BSP_Key);
}
