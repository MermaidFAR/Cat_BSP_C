/**
 * @file erictool.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief EricTool justfloat 调试工具（UART / USB CDC）
 * @version 0.2
 * @date 2025-09-22 0.1 新建（dm02_test）
 * @date 2026-06-01 0.2 适配 H7_BSP：UART 管理对象重命名，bzero→memset，重命名为 EricTool
 * @date 2026-06-03 0.3 恢复 USB CDC 版本
 *
 * @copyright USTC-RoboWalker (c) 2025-2026
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "erictool.h"
#include "alg_basic.h"
#include "sys_critical.h"
#include <stdarg.h>

#include <math.h>
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

Struct_EricTool_USB EricTool_USB = {.Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL, .Variable_Index = -1};
Struct_EricTool_UART EricTool_UART = {.Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL, .Variable_Index = -1};

/* Private function declarations ---------------------------------------------*/

static bool EricTool_Store_Channels(const volatile float **dst, uint8_t *dst_count, uint8_t capacity,
                                    const volatile float *const *channels, uint8_t count);
static uint16_t EricTool_Pack_JustFloat(uint8_t *tx_buffer, const volatile float *const *channels,
                                        const uint8_t *count_ptr, uint32_t frame_tail);
static void EricTool_Parse_Command(const uint8_t *data, uint16_t length, const char *const *names,
                                   uint8_t count, int32_t *variable_index, float *variable_value);

static uint16_t EricTool_UART_Pack_Frame(Struct_EricTool_UART *self);
static uint16_t EricTool_USB_Pack_Frame(Struct_EricTool_USB *self);

void EricTool_Config_Default(Struct_EricTool_Config *config)
{
    *config = (Struct_EricTool_Config){.Frame_Tail = ERICTOOL_DEFAULT_FRAME_TAIL};
}

/* Function prototypes -------------------------------------------------------*/

static bool EricTool_Store_Channels(const volatile float **dst, uint8_t *dst_count, uint8_t capacity,
                                    const volatile float *const *channels, uint8_t count)
{
    if (count > capacity || (count != 0U && channels == NULL))
    {
        return false;
    }
    for (uint8_t i = 0; i < count; i++)
    {
        if (channels[i] == NULL)
        {
            return false;
        }
    }

    const uint32_t primask = SYS_Enter_Critical();
    for (uint8_t i = 0; i < count; i++)
    {
        dst[i] = channels[i];
    }
    *dst_count = count;
    SYS_Exit_Critical(primask);
    return true;
}

static uint16_t EricTool_Pack_JustFloat(uint8_t *tx_buffer, const volatile float *const *channels,
                                        const uint8_t *count_ptr, uint32_t frame_tail)
{
    const volatile float *snapshot[ERICTOOL_MAX_CHANNELS] = {0};

    const uint32_t primask = SYS_Enter_Critical();
    const uint8_t raw_count = *count_ptr;
    const uint8_t safe_count = raw_count <= ERICTOOL_MAX_CHANNELS ? raw_count : ERICTOOL_MAX_CHANNELS;
    for (uint8_t i = 0; i < safe_count; i++)
    {
        snapshot[i] = channels[i];
    }
    SYS_Exit_Critical(primask);

    for (uint8_t i = 0; i < safe_count; i++)
    {
        const float value = snapshot[i] != NULL ? *snapshot[i] : 0.0f;
        memcpy(tx_buffer + (size_t) i * sizeof(float), &value, sizeof(float));
    }

    const size_t payload_bytes = (size_t) safe_count * sizeof(float);
    memcpy(tx_buffer + payload_bytes, &frame_tail, sizeof(frame_tail));
    return (uint16_t) (payload_bytes + sizeof(frame_tail));
}

void EricTool_UART_Set_Data(Struct_EricTool_UART *self, const volatile float *const *Channels, uint8_t Count)
{
    (void) EricTool_Store_Channels(self->Data, &self->Data_Number, ERICTOOL_MAX_CHANNELS, Channels, Count);
}

void EricTool_USB_Set_Data(Struct_EricTool_USB *self, const volatile float *const *Channels, uint8_t Count)
{
    (void) EricTool_Store_Channels(self->Data, &self->Data_Number, ERICTOOL_MAX_CHANNELS, Channels, Count);
}

/**
 * @brief 解析一条 variable:value# 指令；失败输出 index=-1、value=0。
 * @note 只读取 Length 范围，变量名最多 99 字节；支持负数、小数，不支持指数形式。
 */
static void EricTool_Parse_Command(const uint8_t *data, uint16_t length, const char *const *names,
                                   uint8_t count, int32_t *variable_index, float *variable_value)
{
    *variable_index = -1;
    *variable_value = 0.0f;
    if (data == NULL || names == NULL)
    {
        return;
    }

    uint16_t name_length = 0;
    while (name_length < length && name_length < ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH &&
           data[name_length] != ':' && data[name_length] != 0)
    {
        ++name_length;
    }
    if (name_length == 0 || name_length >= length ||
        name_length >= ERICTOOL_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH || data[name_length] != ':')
    {
        return;
    }

    int32_t index = -1;
    for (int i = 0; i < count; ++i)
    {
        if (names[i] != NULL && strlen(names[i]) == name_length && memcmp(data, names[i], name_length) == 0)
        {
            index = i;
            break;
        }
    }
    if (index == -1)
    {
        return;
    }

    uint16_t cursor = name_length + 1;
    float sign = 1.0f;
    if (cursor < length && data[cursor] == '-')
    {
        sign = -1.0f;
        ++cursor;
    }

    float value = 0.0f;
    float decimal_scale = 1.0f;
    bool has_dot = false;
    bool has_digit = false;
    while (cursor < length && data[cursor] != '#')
    {
        const uint8_t ch = data[cursor++];
        if (ch == '.' && !has_dot)
        {
            has_dot = true;
        }
        else if (ch >= '0' && ch <= '9')
        {
            has_digit = true;
            if (has_dot)
            {
                decimal_scale *= 0.1f;
                value += (float) (ch - '0') * decimal_scale;
            }
            else
            {
                value = value * 10.0f + (float) (ch - '0');
            }
            if (Basic_Math_Is_Invalid_Float(value))
            {
                return;
            }
        }
        else
        {
            return;
        }
    }

    if (cursor == length || !has_digit)
    {
        return;
    }

    *variable_index = index;
    *variable_value = sign * value;
}

/**
 * @brief EricTool UART 初始化
 *
 * @param huart                       绑定的 UART 外设句柄
 * @param config 接收变量字典和帧尾，NULL 使用默认配置。
 */
void EricTool_UART_Init(Struct_EricTool_UART *self, const UART_HandleTypeDef *huart,
                        const Struct_EricTool_Config *config)
{
    Struct_UART_Manage_Object *manage = UART_Get_Manage_Object(huart);
    if (manage == NULL)
    {
        return;
    }

    Struct_EricTool_Config defaults;
    if (config == NULL)
    {
        EricTool_Config_Default(&defaults);
        config = &defaults;
    }

    const uint32_t primask = SYS_Enter_Critical();
    self->UART_Manage_Object = manage;
    self->Rx_Variable_Num = config->Rx_Variable_Num;
    self->Rx_Variable_List = config->Rx_Variable_List;
    self->Variable_Index = -1;
    self->Variable_Value = 0.0f;
    self->Frame_Tail = config->Frame_Tail;
    SYS_Exit_Critical(primask);
}

/**
 * @brief UART 接收完成回调（注册到 UART 回调链后由 bsp_uart 触发）
 *
 * @param Rx_Data 接收完毕的缓冲区指针
 * @param Length  本帧字节长度
 */
void EricTool_UART_RxCpltCallback(Struct_EricTool_UART *self, const uint8_t *Rx_Data, uint16_t Length)
{
    int32_t parsed_index = -1;
    float parsed_value = 0.0f;
    EricTool_Parse_Command(Rx_Data, Length, self->Rx_Variable_List, self->Rx_Variable_Num, &parsed_index,
                           &parsed_value);

    const uint32_t primask = SYS_Enter_Critical();
    self->Variable_Index = parsed_index;
    self->Variable_Value = parsed_value;
    SYS_Exit_Critical(primask);
}

/**
 * @brief TIM 1ms 周期发送：打包并发送 justfloat 帧
 * @return HAL 发送状态；忙或失败时不排队，下次调用发送最新数据。
 */
uint8_t EricTool_UART_TIM_1ms_Write_PeriodElapsedCallback(Struct_EricTool_UART *self)
{
    if (self->UART_Manage_Object == NULL)
    {
        return HAL_ERROR;
    }

    const uint16_t frame_length = EricTool_UART_Pack_Frame(self);
    return UART_Transmit_Data(self->UART_Manage_Object->UART_Handler, self->Tx_Buffer, frame_length);
}

static uint16_t EricTool_UART_Pack_Frame(Struct_EricTool_UART *self)
{
    return EricTool_Pack_JustFloat(self->Tx_Buffer, self->Data, &self->Data_Number, self->Frame_Tail);
}

/**
 * @brief EricTool USB CDC 初始化
 *
 * @param config 接收变量字典和帧尾，NULL 使用默认配置。
 */
void EricTool_USB_Init(Struct_EricTool_USB *self, const Struct_EricTool_Config *config)
{
    Struct_EricTool_Config defaults;
    if (config == NULL)
    {
        EricTool_Config_Default(&defaults);
        config = &defaults;
    }

    const uint32_t primask = SYS_Enter_Critical();
    self->Rx_Variable_Num = config->Rx_Variable_Num;
    self->Rx_Variable_List = config->Rx_Variable_List;
    self->Variable_Index = -1;
    self->Variable_Value = 0.0f;
    self->Frame_Tail = config->Frame_Tail;
    SYS_Exit_Critical(primask);
}

/**
 * @brief USB CDC 接收完成回调（注册到 USB 回调链后由 bsp_usb 触发）
 *
 * @param Rx_Data 接收完毕的缓冲区指针
 * @param Length  本帧字节长度
 */
void EricTool_USB_RxCallback(Struct_EricTool_USB *self, const uint8_t *Rx_Data, uint16_t Length)
{
    int32_t parsed_index = -1;
    float parsed_value = 0.0f;
    EricTool_Parse_Command(Rx_Data, Length, self->Rx_Variable_List, self->Rx_Variable_Num, &parsed_index,
                           &parsed_value);

    const uint32_t primask = SYS_Enter_Critical();
    self->Variable_Index = parsed_index;
    self->Variable_Value = parsed_value;
    SYS_Exit_Critical(primask);
}

/**
 * @brief TIM 1ms 周期发送：打包并通过 USB CDC 发送 justfloat 帧
 * @return USB 发送状态（USBD_OK / USBD_BUSY / USBD_FAIL）
 */
uint8_t EricTool_USB_TIM_1ms_Write_PeriodElapsedCallback(Struct_EricTool_USB *self)
{
    const uint16_t frame_length = EricTool_USB_Pack_Frame(self);
    return USB_Transmit_Data(self->Tx_Buffer, frame_length);
}

static uint16_t EricTool_USB_Pack_Frame(Struct_EricTool_USB *self)
{
    return EricTool_Pack_JustFloat(self->Tx_Buffer, self->Data, &self->Data_Number, self->Frame_Tail);
}

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @return int32_t 指令编号，-1 表示未匹配
 */
int32_t EricTool_UART_Get_Variable_Index(const Struct_EricTool_UART *self)
{
    const uint32_t primask = SYS_Enter_Critical();
    const int32_t index = self->Variable_Index;
    SYS_Exit_Critical(primask);
    return (index);
}

/**
 * @brief 获取当前接收的指令值
 *
 * @return float 指令数值
 */
float EricTool_UART_Get_Variable_Value(const Struct_EricTool_UART *self)
{
    const uint32_t primask = SYS_Enter_Critical();
    const float value = self->Variable_Value;
    SYS_Exit_Critical(primask);
    return (value);
}

/**
 * @brief 设置需要发送的变量数据（可变参数，须全部传入非空 const volatile float *）
 *
 * @param Number 数据数量
 * @param ...    各变量的指针（const volatile float *）
 */
void EricTool_UART_Set_Data_Variadic(Struct_EricTool_UART *self, int Number, ...)
{
    if (Number < 0 || Number > ERICTOOL_MAX_CHANNELS)
    {
        return;
    }

    const volatile float *channels[ERICTOOL_MAX_CHANNELS] = {0};
    va_list data_ptr;
    va_start(data_ptr, Number);
    for (int i = 0; i < Number; i++)
    {
        channels[i] = va_arg(data_ptr, const volatile float *);
    }
    va_end(data_ptr);

    EricTool_UART_Set_Data(self, channels, (uint8_t) Number);
}

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @return int32_t 指令编号，-1 表示未匹配
 */
int32_t EricTool_USB_Get_Variable_Index(const Struct_EricTool_USB *self)
{
    const uint32_t primask = SYS_Enter_Critical();
    const int32_t index = self->Variable_Index;
    SYS_Exit_Critical(primask);
    return (index);
}

/**
 * @brief 获取当前接收的指令值
 *
 * @return float 指令数值
 */
float EricTool_USB_Get_Variable_Value(const Struct_EricTool_USB *self)
{
    const uint32_t primask = SYS_Enter_Critical();
    const float value = self->Variable_Value;
    SYS_Exit_Critical(primask);
    return (value);
}

/**
 * @brief 设置需要发送的变量数据（可变参数，须全部传入非空 const volatile float *）
 *
 * @param Number 数据数量
 * @param ...    各变量的指针（const volatile float *）
 */
void EricTool_USB_Set_Data_Variadic(Struct_EricTool_USB *self, int Number, ...)
{
    if (Number < 0 || Number > ERICTOOL_MAX_CHANNELS)
    {
        return;
    }

    const volatile float *channels[ERICTOOL_MAX_CHANNELS] = {0};
    va_list data_ptr;
    va_start(data_ptr, Number);
    for (int i = 0; i < Number; i++)
    {
        channels[i] = va_arg(data_ptr, const volatile float *);
    }
    va_end(data_ptr);

    EricTool_USB_Set_Data(self, channels, (uint8_t) Number);
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
