#ifndef AUDIT_DEVICES_UART_H
#define AUDIT_DEVICES_UART_H

#include <stdint.h>
typedef struct { unsigned instance; } UART_HandleTypeDef;
typedef struct { UART_HandleTypeDef *UART_Handler; } Struct_UART_Manage_Object;
enum { HAL_ERROR = 1 };

Struct_UART_Manage_Object *UART_Get_Manage_Object(const UART_HandleTypeDef *huart);
uint8_t UART_Transmit_Data(UART_HandleTypeDef *huart, uint8_t *data, uint16_t length);
#endif
