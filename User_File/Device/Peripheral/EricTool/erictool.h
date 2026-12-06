/**
 * @file erictool.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief EricTool justfloat 调试工具（UART / USB CDC）
 * @version 0.2
 * @date 2025-09-22 0.1 新建（dm02_test）
 * @date 2026-06-01 0.2 适配 H7_BSP：UART 管理对象命名，重命名为 EricTool
 * @date 2026-06-03 0.3 恢复 USB CDC 版本
 *
 * @copyright USTC-RoboWalker (c) 2025-2026
 *
 */

#ifndef ERICTOOL_H
#define ERICTOOL_H

/* Includes ------------------------------------------------------------------*/

#include "bsp_uart.h"
#include "bsp_usb.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros -----------------------------------------------------------*/

#define ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH (100)
#define ERICTOOL_MAX_CHANNELS (24)
#define ERICTOOL_DEFAULT_FRAME_TAIL (0x7f800000U)
#define ERICTOOL_TX_BUFFER_SIZE (ERICTOOL_MAX_CHANNELS * sizeof(float) + sizeof(uint32_t))

/* Exported types ------------------------------------------------------------*/

/**
 * @brief UART 和 USB 共用的 EricTool 配置
 * @note  上行：justfloat 帧（N×float + 4B 帧尾 0x7f800000）
 *        下行：文本指令 "variable:value#"，成功后可读取字典索引和值；非法帧返回索引 -1、值 0
 */
typedef struct Struct_EricTool_Config
{
    uint8_t Rx_Variable_Num;
    const char *const *Rx_Variable_List;
    uint32_t Frame_Tail;
} Struct_EricTool_Config;

void EricTool_Config_Default(Struct_EricTool_Config *config);

typedef struct Struct_EricTool_UART
{
    Struct_UART_Manage_Object *UART_Manage_Object;
    uint8_t Rx_Variable_Num;
    const char *const *Rx_Variable_List;
    uint32_t Frame_Tail;
    uint8_t Tx_Buffer[ERICTOOL_TX_BUFFER_SIZE];
    const volatile float *Data[ERICTOOL_MAX_CHANNELS];
    uint8_t Data_Number;
    volatile int32_t Variable_Index;
    volatile float Variable_Value;
} Struct_EricTool_UART;
extern Struct_EricTool_UART EricTool_UART;

typedef struct Struct_EricTool_USB
{
    uint8_t Rx_Variable_Num;
    const char *const *Rx_Variable_List;
    uint32_t Frame_Tail;
    uint8_t Tx_Buffer[ERICTOOL_TX_BUFFER_SIZE];
    const volatile float *Data[ERICTOOL_MAX_CHANNELS];
    uint8_t Data_Number;
    volatile int32_t Variable_Index;
    volatile float Variable_Value;
} Struct_EricTool_USB;
extern Struct_EricTool_USB EricTool_USB;

void EricTool_UART_Set_Data(Struct_EricTool_UART *self, const volatile float *const *Channels, uint8_t Count);
void EricTool_USB_Set_Data(Struct_EricTool_USB *self, const volatile float *const *Channels, uint8_t Count);
void EricTool_UART_Init(Struct_EricTool_UART *self, const UART_HandleTypeDef *huart,
                        const Struct_EricTool_Config *config);
void EricTool_UART_RxCpltCallback(Struct_EricTool_UART *self, const uint8_t *Rx_Data, uint16_t Length);
uint8_t EricTool_UART_TIM_1ms_Write_PeriodElapsedCallback(Struct_EricTool_UART *self);
void EricTool_USB_Init(Struct_EricTool_USB *self, const Struct_EricTool_Config *config);
void EricTool_USB_RxCallback(Struct_EricTool_USB *self, const uint8_t *Rx_Data, uint16_t Length);
uint8_t EricTool_USB_TIM_1ms_Write_PeriodElapsedCallback(Struct_EricTool_USB *self);
int32_t EricTool_UART_Get_Variable_Index(const Struct_EricTool_UART *self);
float EricTool_UART_Get_Variable_Value(const Struct_EricTool_UART *self);
void EricTool_UART_Set_Data_Variadic(Struct_EricTool_UART *self, int Number, ...);
int32_t EricTool_USB_Get_Variable_Index(const Struct_EricTool_USB *self);
float EricTool_USB_Get_Variable_Value(const Struct_EricTool_USB *self);
void EricTool_USB_Set_Data_Variadic(Struct_EricTool_USB *self, int Number, ...);

#ifdef __cplusplus
}
#endif

#endif
