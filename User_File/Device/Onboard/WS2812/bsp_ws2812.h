/**
 * @file bsp_ws2812.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载LED灯珠
 * @version 0.1
 * @date 2025-08-14 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_WS2812_H
#define BSP_WS2812_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include "bsp_spi.h"
#include "sys_critical.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Exported types ------------------------------------------------------------*/

    /**
     * @brief WS2812单个灯珠颜色值
     *
     */
    typedef struct Struct_WS2812_Color
    {
        uint8_t Red;
        uint8_t Green;
        uint8_t Blue;
    } Struct_WS2812_Color;

    typedef struct Struct_WS2812
    {
        Struct_SPI_Manage_Object *SPI_Manage_Object;
        Struct_WS2812_Color Color;
        Struct_WS2812_Color Last_Written_Color;
        bool Has_Written_Color;
    } Struct_WS2812;

    extern const Struct_WS2812_Color WS2812_COLOR_BLACK;
    extern const Struct_WS2812_Color WS2812_COLOR_WHITE;
    extern const Struct_WS2812_Color WS2812_COLOR_RED;
    extern const Struct_WS2812_Color WS2812_COLOR_GREEN;
    extern const Struct_WS2812_Color WS2812_COLOR_BLUE;
    extern const Struct_WS2812_Color WS2812_COLOR_YELLOW;
    extern const Struct_WS2812_Color WS2812_COLOR_CYAN;
    extern const Struct_WS2812_Color WS2812_COLOR_MAGENTA;
    extern Struct_WS2812 BSP_WS2812;

    void WS2812_Set_Red(Struct_WS2812 *self, uint8_t red);
    void WS2812_Set_Green(Struct_WS2812 *self, uint8_t green);
    void WS2812_Set_Blue(Struct_WS2812 *self, uint8_t blue);
    void WS2812_Set_RGB(Struct_WS2812 *self, uint8_t red, uint8_t green, uint8_t blue);
    void WS2812_Set_Color(Struct_WS2812 *self, const Struct_WS2812_Color *color, float brightness);
    void WS2812_Init_RGB(Struct_WS2812 *self, uint8_t red, uint8_t green, uint8_t blue);
    void WS2812_TIM_10ms_Write_PeriodElapsedCallback(Struct_WS2812 *self);
    void WS2812_Default(Struct_WS2812 *self);
    void WS2812_Init(Struct_WS2812 *self);
    void BSP_WS2812_TIM_10ms_Write_PeriodElapsedCallback(void);

#ifdef __cplusplus
}
#endif

#endif
