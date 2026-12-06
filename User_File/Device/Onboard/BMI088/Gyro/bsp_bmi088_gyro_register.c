/**
 * @file bsp_bmi088_gyro_register.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之陀螺仪寄存器
 * @version 0.1
 * @date 2025-08-19 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088_gyro_register.h"

_Static_assert(offsetof(Struct_BMI088_Gyro_Register, RATE_X_RO) == 0x02, "RATE_X_RO register offset");
_Static_assert(offsetof(Struct_BMI088_Gyro_Register, FIFO_STATUS_RO) == 0x0e, "FIFO_STATUS_RO register offset");
_Static_assert(offsetof(Struct_BMI088_Gyro_Register, FIFO_DATA_RO) == 0x3f, "FIFO_DATA_RO register offset");
