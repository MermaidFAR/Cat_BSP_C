/**
 * @file bsp_bmi088_accel_register.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之加速度计寄存器
 * @version 0.1
 * @date 2025-08-14 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088_accel_register.h"

_Static_assert(offsetof(Struct_BMI088_Accel_Register, ACC_X_RO) == 0x12, "ACC_X_RO register offset");
_Static_assert(offsetof(Struct_BMI088_Accel_Register, TEMP_MSB_RO) == 0x22, "TEMP_MSB_RO register offset");
_Static_assert(offsetof(Struct_BMI088_Accel_Register, ACC_SOFTRESET_WO) == 0x7e, "ACC_SOFTRESET_WO register offset");
