/**
 * @file bsp_ws2812.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 板载LED灯珠
 * @version 0.1
 * @date 2025-08-14 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_ws2812.h"

/* Private variables ---------------------------------------------------------*/

// 纯黑
const Struct_WS2812_Color WS2812_COLOR_BLACK = {0, 0, 0};
// 纯白
const Struct_WS2812_Color WS2812_COLOR_WHITE = {255, 255, 255};

// 纯红
const Struct_WS2812_Color WS2812_COLOR_RED = {255, 0, 0};
// 纯绿
const Struct_WS2812_Color WS2812_COLOR_GREEN = {0, 255, 0};
// 纯蓝
const Struct_WS2812_Color WS2812_COLOR_BLUE = {0, 0, 255};

// 黄色
const Struct_WS2812_Color WS2812_COLOR_YELLOW = {255, 255, 0};
// 青色
const Struct_WS2812_Color WS2812_COLOR_CYAN = {0, 255, 255};
// 品红
const Struct_WS2812_Color WS2812_COLOR_MAGENTA = {255, 0, 255};

Struct_WS2812 BSP_WS2812;

#define LEVEL_0 0x60U
#define LEVEL_1 0x78U

/**
 * @brief 设置红色值
 *
 * @param red 红色分量
 */
void WS2812_Set_Red(Struct_WS2812 *self, uint8_t red)
{
    WS2812_Set_RGB(self, red, 0, 0);
}

/**
 * @brief 设置绿色值
 *
 * @param green 绿色分量
 */
void WS2812_Set_Green(Struct_WS2812 *self, uint8_t green)
{
    WS2812_Set_RGB(self, 0, green, 0);
}

/**
 * @brief 设置蓝色值
 *
 * @param blue 蓝色分量
 */
void WS2812_Set_Blue(Struct_WS2812 *self, uint8_t blue)
{
    WS2812_Set_RGB(self, 0, 0, blue);
}

/**
 * @brief 设置RGB颜色值
 *
 * @param red 红色分量
 * @param green 绿色分量
 * @param blue 蓝色分量
 */
void WS2812_Set_RGB(Struct_WS2812 *self, uint8_t red, uint8_t green, uint8_t blue)
{
    const Struct_WS2812_Color next_color = {red, green, blue};
    const uint32_t primask = SYS_Enter_Critical();
    self->Color = next_color;
    SYS_Exit_Critical(primask);
}

/**
 * @brief 设置颜色值
 *
 * @param color 颜色值
 * @param brightness 各颜色通道的亮度比例，范围 [0, 1]。
 */
void WS2812_Set_Color(Struct_WS2812 *self, const Struct_WS2812_Color *color, float brightness)
{
    brightness = Basic_Math_Is_Invalid_Float(brightness) ? 0.0f : Basic_Math_Constrain_f32(brightness, 0.0f, 1.0f);
    WS2812_Set_RGB(self, (uint8_t) ((float) color->Red * brightness),
                   (uint8_t) ((float) color->Green * brightness),
                   (uint8_t) ((float) color->Blue * brightness));
}

/**
 * @brief WS2812单个灯珠初始化, 默认灯灭
 *
 * @param red 红色分量
 * @param green 绿色分量
 * @param blue 蓝色分量
 */
void WS2812_Init_RGB(Struct_WS2812 *self, uint8_t red, uint8_t green, uint8_t blue)
{
    self->SPI_Manage_Object = &SPI6_Manage_Object;

    self->Color.Red = red;
    self->Color.Green = green;
    self->Color.Blue = blue;
    self->Has_Written_Color = false;
}

/**
 * @brief TIM定时器中断增加数据到发送缓冲区
 *
 */
void WS2812_TIM_10ms_Write_PeriodElapsedCallback(Struct_WS2812 *self)
{
    const uint32_t primask = SYS_Enter_Critical();
    const Struct_WS2812_Color color = self->Color;
    SYS_Exit_Critical(primask);
    if (self->Has_Written_Color &&
        color.Red == self->Last_Written_Color.Red &&
        color.Green == self->Last_Written_Color.Green &&
        color.Blue == self->Last_Written_Color.Blue)
    {
        return;
    }

    uint8_t tmp_buffer[25] = {0};

    for (uint8_t i = 0; i < 8; i++)
    {
        tmp_buffer[7 - i] = (color.Green & (1 << i)) ? LEVEL_1 : LEVEL_0;
        tmp_buffer[15 - i] = (color.Red & (1 << i)) ? LEVEL_1 : LEVEL_0;
        tmp_buffer[23 - i] = (color.Blue & (1 << i)) ? LEVEL_1 : LEVEL_0;
    }

    if (SPI_Transmit_Data(self->SPI_Manage_Object->SPI_Handler, NULL, 0, GPIO_PIN_SET,
                          tmp_buffer, sizeof(tmp_buffer), false) == HAL_OK)
    {
        self->Last_Written_Color = color;
        self->Has_Written_Color = true;
    }
}

void WS2812_Default(Struct_WS2812 *self)
{
    *self = (Struct_WS2812){0};
}

void WS2812_Init(Struct_WS2812 *self)
{
    WS2812_Init_RGB(self, 0U, 0U, 0U);
}

void BSP_WS2812_TIM_10ms_Write_PeriodElapsedCallback(void)
{
    WS2812_TIM_10ms_Write_PeriodElapsedCallback(&BSP_WS2812);
}
