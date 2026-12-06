/**
 * @file bsp_w25q64jv.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief W25Q64JV 外部 Flash 器件层驱动
 * @version 0.1
 * @date 2025-10-15 0.1 新建文档
 * @date 2026-06-02 0.2 迁移至 H7_BSP: 改短名 include, 去除多余 HAL include
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_W25Q64JV_H
#define BSP_W25Q64JV_H

/* Includes ------------------------------------------------------------------*/

#include "bsp_ospi.h"
#include "bsp_w25q64jv_register.h"
#include "cmsis_os2.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Private macros ------------------------------------------------------------*/

#define W25Q64JV_FLASH_SIZE 0x00800000U
#define W25Q64JV_PAGE_SIZE 256U
#define W25Q64JV_SECTOR_SIZE 4096U

    typedef enum Enum_W25Q64JV_Mode
    {
        W25Q64JV_MODE_NORMAL = 0,
        W25Q64JV_MODE_MEMORY_MAPPED,
    } Enum_W25Q64JV_Mode;

    typedef enum Enum_W25Q64JV_Recovery_State
    {
        W25Q64JV_RECOVERY_NONE,
        W25Q64JV_RECOVERY_DRAINING,
        W25Q64JV_RECOVERY_WAIT_FLASH
    } Enum_W25Q64JV_Recovery_State;

    typedef struct Struct_W25Q64JV
    {
        bool Initialized;
        osThreadId_t Sequence_Owner;
        Struct_OSPI_Manage_Object *OSPI_Manage_Object;
        Enum_W25Q64JV_Mode Flash_Mode;
        volatile bool Write_Enable_Activated_Flag;
        volatile bool Busy_Flag;
        volatile uint64_t Busy_Timestamp;
        OSPI_RegularCmdTypeDef Command;
        volatile uint32_t Current_Instruction;
        volatile uint64_t Current_Auto_Polling_Timeout;
        volatile uint32_t Auto_Polling_Error_Count;
        volatile bool Auto_Polling_Pending;
        volatile Enum_W25Q64JV_Recovery_State Recovery_State;
        uint32_t Last_Fault_Sequence;
    } Struct_W25Q64JV;

    extern Struct_W25Q64JV BSP_W25Q64JV;

    bool W25Q64JV_Is_Initialized(const Struct_W25Q64JV *self);
    bool W25Q64JV_Is_Ready(const Struct_W25Q64JV *self);
    uint32_t W25Q64JV_Get_Auto_Polling_Error_Count(const Struct_W25Q64JV *self);
    bool W25Q64JV_Get_Buffer(Struct_W25Q64JV *self, uint32_t Address, uint16_t Length);
    bool W25Q64JV_Set_Write_Enable(Struct_W25Q64JV *self);
    bool W25Q64JV_Set_Sector_Erased(Struct_W25Q64JV *self, uint32_t Address);
    bool W25Q64JV_Set_Block_Erased_32K(Struct_W25Q64JV *self, uint32_t Address);
    bool W25Q64JV_Set_Block_Erased_64K(Struct_W25Q64JV *self, uint32_t Address);
    void W25Q64JV_Set_Chip_Erased(Struct_W25Q64JV *self);
    bool W25Q64JV_Set_Buffer(Struct_W25Q64JV *self, const uint8_t *Buffer, uint32_t Address, uint16_t Length);
    bool W25Q64JV_Read_Data(Struct_W25Q64JV *self, void *Dest, uint32_t Address, uint32_t Length);
    bool W25Q64JV_Write_Data(Struct_W25Q64JV *self, const void *Src, uint32_t Address, uint32_t Length);
    bool W25Q64JV_Init_Mode(Struct_W25Q64JV *self, Enum_W25Q64JV_Mode flash_mode);
    void W25Q64JV_Enable_Quad_Mode(Struct_W25Q64JV *self);
    void W25Q64JV_OSPI_StatusMatchCallback(Struct_W25Q64JV *self);
    void W25Q64JV_OSPI_RxCallback(Struct_W25Q64JV *self);
    void W25Q64JV_OSPI_TxCallback(Struct_W25Q64JV *self);
    void W25Q64JV_TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback(Struct_W25Q64JV *self);
    void W25Q64JV_Default(Struct_W25Q64JV *self);
    bool W25Q64JV_Init(Struct_W25Q64JV *self);

#ifdef __cplusplus
}
#endif

#endif
