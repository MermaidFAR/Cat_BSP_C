/**
 * @file bsp_w25q64jv.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief W25Q64JV 外部 Flash 器件层驱动
 * @version 0.1
 * @date 2025-10-15 0.1 新建文档
 * @date 2026-06-02 0.2 迁移至 H7_BSP: 改短名 include
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_w25q64jv.h"
#include "sys_critical.h"

/* Private variables ---------------------------------------------------------*/

Struct_W25Q64JV BSP_W25Q64JV;

// W25Q64JV默认命令配置（JEDEC ID读取）
static const OSPI_RegularCmdTypeDef COMMAND_DEFAULT_CONFIG = {
    .OperationType = HAL_OSPI_OPTYPE_COMMON_CFG,
    .FlashId = HAL_OSPI_FLASH_ID_1,
    .Instruction = W25Q64JV_COMMAND_JEDEC_ID,
    .InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE,
    .InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS,
    .InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE,
    .Address = 0,
    .AddressMode = HAL_OSPI_ADDRESS_NONE,
    .AddressSize = HAL_OSPI_ADDRESS_24_BITS,
    .AddressDtrMode = HAL_OSPI_ADDRESS_DTR_DISABLE,
    .AlternateBytes = 0,
    .AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE,
    .AlternateBytesSize = 0,
    .AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE,
    .DataMode = HAL_OSPI_DATA_NONE,
    .NbData = 0,
    .DataDtrMode = HAL_OSPI_DATA_DTR_DISABLE,
    .DummyCycles = 0,
    .DQSMode = HAL_OSPI_DQS_DISABLE,
    .SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD,
};

// W25Q64JV默认自动轮询配置（轮询 WIP bit = SR1[0]）
static const OSPI_AutoPollingTypeDef AUTO_POLLING_DEFAULT_CONFIG = {
    .Match = 0x00,
    .Mask = 0x01,
    .MatchMode = HAL_OSPI_MATCH_MODE_AND,
    .AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE,
    .Interval = 5,
};

// 轮询超时时间（微秒）
static const uint64_t AUTOPOLLING_DEFAULT_TIMEOUT = 5000000;          // 5000ms
static const uint64_t AUTOPOLLING_SECTOR_ERASED_TIMEOUT = 800000;     // 800ms (2x tSE_max=400ms)
static const uint64_t AUTOPOLLING_BLOCK_ERASED_32K_TIMEOUT = 1600000; // 1600ms
static const uint64_t AUTOPOLLING_BLOCK_ERASED_64K_TIMEOUT = 2000000; // 2000ms
static const uint64_t AUTOPOLLING_CHIP_ERASED_TIMEOUT = 100000000;    // 100000ms

static bool W25Q64JV_Is_Busy(const Struct_W25Q64JV *self);
static bool W25Q64JV_Check_Transfer_Status(Struct_W25Q64JV *self, HAL_StatusTypeDef status, bool command_already_issued);
static bool W25Q64JV_Wait_Ready(Struct_W25Q64JV *self);
static bool W25Q64JV_Read_Claimed(Struct_W25Q64JV *self, void *Dest, uint32_t Address, uint32_t Length);
static bool W25Q64JV_Write_Claimed(Struct_W25Q64JV *self, const void *Src, uint32_t Address, uint32_t Length);
static bool W25Q64JV_Claim_Sequence(Struct_W25Q64JV *self);
static void W25Q64JV_Release_Sequence(Struct_W25Q64JV *self);
static bool W25Q64JV_Start_Transfer(Struct_W25Q64JV *self);
static void W25Q64JV_Enable_Quad_Mode_Claimed(Struct_W25Q64JV *self);
static bool W25Q64JV_Auto_Polling_With_Timeout(Struct_W25Q64JV *self);

bool W25Q64JV_Is_Initialized(const Struct_W25Q64JV *self)
{
    return self->Initialized;
}

bool W25Q64JV_Is_Ready(const Struct_W25Q64JV *self)
{
    return self->Initialized && !W25Q64JV_Is_Busy(self);
}

uint32_t W25Q64JV_Get_Auto_Polling_Error_Count(const Struct_W25Q64JV *self)
{
    return self->Auto_Polling_Error_Count;
}

static bool W25Q64JV_Is_Busy(const Struct_W25Q64JV *self)
{
    return self->Busy_Flag;
}

static bool W25Q64JV_Check_Transfer_Status(Struct_W25Q64JV *self, HAL_StatusTypeDef status, bool command_already_issued)
{
    if (status == HAL_OK)
    {
        return true;
    }
    self->Auto_Polling_Pending = false;
    self->Write_Enable_Activated_Flag = false;
    self->Auto_Polling_Error_Count++;
    if (command_already_issued)
        self->Recovery_State = W25Q64JV_RECOVERY_DRAINING;
    else
        self->Busy_Flag = false;
    return false;
}

static bool W25Q64JV_Wait_Ready(Struct_W25Q64JV *self)
{
    const uint32_t timeout_ticks = (uint32_t) ((500ULL * osKernelGetTickFreq() + 999ULL) / 1000ULL);
    const uint32_t start_tick = osKernelGetTickCount();
    while (!W25Q64JV_Is_Ready(self))
    {
        if (osKernelGetTickCount() - start_tick >= timeout_ticks || osDelay(1U) != osOK)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 读数据（1-4-4 Quad I/O 快速读）
 *
 * @param Address 起始地址
 * @param Length  读取字节数（≤ OSPI_BUFFER_SIZE）
 */
bool W25Q64JV_Get_Buffer(Struct_W25Q64JV *self, uint32_t Address, uint16_t Length)
{
    if (Length == 0U || Length > OSPI_BUFFER_SIZE ||
        Address >= W25Q64JV_FLASH_SIZE || Length > (W25Q64JV_FLASH_SIZE - Address) || !W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_FAST_READ_QUAD_IO;
    self->Command.Address = Address;
    self->Command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
    self->Command.DataMode = HAL_OSPI_DATA_4_LINES;
    self->Command.DummyCycles = 6;
    self->Command.NbData = Length;
    self->Current_Instruction = W25Q64JV_COMMAND_FAST_READ_QUAD_IO;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    return W25Q64JV_Check_Transfer_Status(self, OSPI_Command_Receive_Data(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false);
}

/**
 * @brief 发送写使能指令（06h），后续写/擦操作必须先调用
 *
 */
bool W25Q64JV_Set_Write_Enable(Struct_W25Q64JV *self)
{
    if (!W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_WRITE_ENABLE;
    self->Current_Instruction = W25Q64JV_COMMAND_WRITE_ENABLE;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return false;
    }
    return W25Q64JV_Auto_Polling_With_Timeout(self);
}

/**
 * @brief 擦除单个 Sector（4KB），地址必须 4096 字节对齐
 *
 */
bool W25Q64JV_Set_Sector_Erased(Struct_W25Q64JV *self, uint32_t Address)
{
    if (!W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    if (!self->Write_Enable_Activated_Flag)
    {
        self->Busy_Flag = false;
        return false;
    }

    if ((Address % W25Q64JV_SECTOR_SIZE) != 0U || Address >= W25Q64JV_FLASH_SIZE)
    {
        self->Busy_Flag = false;
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_SECTOR_ERASE;
    self->Command.Address = Address;
    self->Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    self->Current_Instruction = W25Q64JV_COMMAND_SECTOR_ERASE;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_SECTOR_ERASED_TIMEOUT;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return false;
    }
    return W25Q64JV_Auto_Polling_With_Timeout(self);
}

/**
 * @brief 擦除单个 32K Block，地址必须 32768 字节对齐
 *
 */
bool W25Q64JV_Set_Block_Erased_32K(Struct_W25Q64JV *self, uint32_t Address)
{
    if (Address >= W25Q64JV_FLASH_SIZE || (Address % 32768U) != 0U || !W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    if (!self->Write_Enable_Activated_Flag)
    {
        self->Busy_Flag = false;
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_BLOCK_ERASE_32K;
    self->Command.Address = Address;
    self->Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    self->Current_Instruction = W25Q64JV_COMMAND_BLOCK_ERASE_32K;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_BLOCK_ERASED_32K_TIMEOUT;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return false;
    }
    return W25Q64JV_Auto_Polling_With_Timeout(self);
}

/**
 * @brief 擦除单个 64K Block，地址必须 65536 字节对齐
 *
 */
bool W25Q64JV_Set_Block_Erased_64K(Struct_W25Q64JV *self, uint32_t Address)
{
    if (Address >= W25Q64JV_FLASH_SIZE || (Address % 65536U) != 0U || !W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    if (!self->Write_Enable_Activated_Flag)
    {
        self->Busy_Flag = false;
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_BLOCK_ERASE_64K;
    self->Command.Address = Address;
    self->Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    self->Current_Instruction = W25Q64JV_COMMAND_BLOCK_ERASE_64K;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_BLOCK_ERASED_64K_TIMEOUT;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return false;
    }
    return W25Q64JV_Auto_Polling_With_Timeout(self);
}

/**
 * @brief 擦除整片 Chip（耗时约 100s）
 *
 */
void W25Q64JV_Set_Chip_Erased(Struct_W25Q64JV *self)
{
    if (!W25Q64JV_Start_Transfer(self))
    {
        return;
    }

    if (!self->Write_Enable_Activated_Flag)
    {
        self->Busy_Flag = false;
        return;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_CHIP_ERASE;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return;
    }

    self->Current_Instruction = W25Q64JV_COMMAND_CHIP_ERASE;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_CHIP_ERASED_TIMEOUT;
    W25Q64JV_Auto_Polling_With_Timeout(self);
}

/**
 * @brief 页写数据（1-1-4 Quad 页编程）
 *        写前调用 Set_Write_Enable() 并等待就绪。DMA 发送完成后由 1 ms 任务启动 WIP 轮询。
 *
 * @param Buffer  源数据指针
 * @param Address 目标地址（不跨 Page，即 Address%256 + Length ≤ 256）
 * @param Length  写入字节数
 */
bool W25Q64JV_Set_Buffer(Struct_W25Q64JV *self, const uint8_t *Buffer, uint32_t Address, uint16_t Length)
{
    if (Buffer == NULL || Length == 0U || Length > W25Q64JV_PAGE_SIZE ||
        Address >= W25Q64JV_FLASH_SIZE || Length > (W25Q64JV_FLASH_SIZE - Address) || !W25Q64JV_Start_Transfer(self))
    {
        return false;
    }

    if (!self->Write_Enable_Activated_Flag)
    {
        self->Busy_Flag = false;
        return false;
    }

    // 不允许跨 Page（256B 边界）写
    if ((Address % W25Q64JV_PAGE_SIZE) + Length > W25Q64JV_PAGE_SIZE)
    {
        self->Busy_Flag = false;
        return false;
    }

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_QUAD_INPUT_PAGE_PROGRAM;
    self->Command.Address = Address;
    self->Command.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
    self->Command.DataMode = HAL_OSPI_DATA_4_LINES;
    self->Command.NbData = Length;
    memcpy(self->OSPI_Manage_Object->Tx_Buffer, Buffer, Length);
    self->Current_Instruction = W25Q64JV_COMMAND_QUAD_INPUT_PAGE_PROGRAM;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    return W25Q64JV_Check_Transfer_Status(self, OSPI_Command_Transmit_Data(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false);
}

/**
 * @brief 在芯片地址范围内分块读取，等待每块 DMA 和状态轮询完成。
 * @note 在可阻塞的任务中调用。返回 false 时，目标缓冲区可能已收到前几块。
 */
bool W25Q64JV_Read_Data(Struct_W25Q64JV *self, void *Dest, uint32_t Address, uint32_t Length)
{
    if (Length == 0U)
    {
        return true;
    }
    if (Dest == NULL || Address >= W25Q64JV_FLASH_SIZE ||
        Length > (W25Q64JV_FLASH_SIZE - Address) || !W25Q64JV_Claim_Sequence(self))
    {
        return false;
    }
    const bool result = W25Q64JV_Read_Claimed(self, Dest, Address, Length);
    W25Q64JV_Release_Sequence(self);
    return result;
}

static bool W25Q64JV_Read_Claimed(Struct_W25Q64JV *self, void *Dest, uint32_t Address, uint32_t Length)
{
    uint8_t *dst = (uint8_t *) Dest;
    uint32_t addr = Address;
    uint32_t remaining = Length;
    const uint32_t error_count = W25Q64JV_Get_Auto_Polling_Error_Count(self);

    while (remaining > 0)
    {
        const uint16_t chunk = (uint16_t) ((remaining > OSPI_BUFFER_SIZE) ? OSPI_BUFFER_SIZE : remaining);

        if (!W25Q64JV_Get_Buffer(self, addr, chunk))
        {
            return false;
        }
        if (!W25Q64JV_Wait_Ready(self) || W25Q64JV_Get_Auto_Polling_Error_Count(self) != error_count)
        {
            return false;
        }

        memcpy(dst, self->OSPI_Manage_Object->Rx_Buffer, chunk);

        dst += chunk;
        addr += chunk;
        remaining -= chunk;
    }
    return true;
}

/**
 * @brief 在芯片地址范围内分次编程，每页独立执行写使能和完成等待。
 * @note 在可阻塞的任务中调用。扇区擦除由调用方安排，返回 false 时前几页可能已写入。
 */
bool W25Q64JV_Write_Data(Struct_W25Q64JV *self, const void *Src, uint32_t Address, uint32_t Length)
{
    if (Length == 0U)
    {
        return true;
    }
    if (Src == NULL || Address >= W25Q64JV_FLASH_SIZE ||
        Length > (W25Q64JV_FLASH_SIZE - Address) || !W25Q64JV_Claim_Sequence(self))
    {
        return false;
    }
    const bool result = W25Q64JV_Write_Claimed(self, Src, Address, Length);
    W25Q64JV_Release_Sequence(self);
    return result;
}

static bool W25Q64JV_Write_Claimed(Struct_W25Q64JV *self, const void *Src, uint32_t Address, uint32_t Length)
{
    const uint8_t *src = (const uint8_t *) Src;
    uint32_t addr = Address;
    uint32_t remaining = Length;
    const uint32_t error_count = W25Q64JV_Get_Auto_Polling_Error_Count(self);

    while (remaining > 0)
    {
        const uint32_t page_remain = W25Q64JV_PAGE_SIZE - (addr % W25Q64JV_PAGE_SIZE);
        const uint16_t chunk = (uint16_t) ((remaining > page_remain) ? page_remain : remaining);

        if (!W25Q64JV_Set_Write_Enable(self))
        {
            return false;
        }
        if (!W25Q64JV_Wait_Ready(self) || W25Q64JV_Get_Auto_Polling_Error_Count(self) != error_count)
        {
            return false;
        }

        if (!W25Q64JV_Set_Buffer(self, src, addr, chunk))
        {
            return false;
        }
        if (!W25Q64JV_Wait_Ready(self) || W25Q64JV_Get_Auto_Polling_Error_Count(self) != error_count)
        {
            return false;
        }

        src += chunk;
        addr += chunk;
        remaining -= chunk;
    }
    return true;
}

/**
 * @brief 初始化 W25Q64JV，有限次读取 JEDEC ID，失败返回 false
 *
 * @param flash_mode 工作模式（Normal / MemoryMapped）
 */
bool W25Q64JV_Init_Mode(Struct_W25Q64JV *self, Enum_W25Q64JV_Mode flash_mode)
{
    self->Initialized = false;
    self->Busy_Flag = false;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    self->Auto_Polling_Pending = false;
    self->Write_Enable_Activated_Flag = false;
    self->OSPI_Manage_Object = &OSPI2_Manage_Object;
    self->Flash_Mode = flash_mode;
    self->Recovery_State = W25Q64JV_RECOVERY_NONE;
    self->Last_Fault_Sequence = self->OSPI_Manage_Object->Fault_Sequence;

    OSPI_HandleTypeDef *hospi = self->OSPI_Manage_Object->OSPI_Handler;
    if (hospi == NULL)
    {
        return false;
    }

    // JEDEC ID 只有 3 字节，用阻塞收包等待实际完成，启动阶段无需 DMA 回调。
    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.DataMode = HAL_OSPI_DATA_1_LINE;
    self->Command.NbData = 3;
    bool id_valid = false;
    for (uint8_t attempt = 0; attempt < 5 && !id_valid; attempt++)
    {
        uint8_t id[3];
        id_valid = OSPI_Command(hospi, &self->Command) == HAL_OK &&
                   HAL_OSPI_Receive(hospi, id, hospi->Timeout) == HAL_OK &&
                   id[0] == 0xef && id[1] == 0x40 && id[2] == 0x17;
    }
    if (!id_valid)
    {
        return false;
    }

    if (flash_mode == W25Q64JV_MODE_MEMORY_MAPPED)
    {
        // 配置内存映射模式（Quad I/O 快速读）
        self->Command = COMMAND_DEFAULT_CONFIG;
        self->Command.Instruction = W25Q64JV_COMMAND_FAST_READ_QUAD_IO;
        self->Command.AddressMode = HAL_OSPI_ADDRESS_4_LINES;
        self->Command.DataMode = HAL_OSPI_DATA_4_LINES;
        self->Command.DummyCycles = 6;
        if (OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command) != HAL_OK)
        {
            return false;
        }

        OSPI_MemoryMappedTypeDef tmp_config = {0};
        if (HAL_OSPI_MemoryMapped(self->OSPI_Manage_Object->OSPI_Handler, &tmp_config) != HAL_OK)
        {
            return false;
        }
    }
    self->Initialized = true;
    return true;
}

static bool W25Q64JV_Claim_Sequence(Struct_W25Q64JV *self)
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : NULL;
    const uint32_t mask = SYS_Enter_Critical();
    const bool claimed = caller != NULL && self->Sequence_Owner == NULL && self->Initialized && !W25Q64JV_Is_Busy(self);
    if (claimed)
        self->Sequence_Owner = caller;
    SYS_Exit_Critical(mask);
    return claimed;
}

static void W25Q64JV_Release_Sequence(Struct_W25Q64JV *self)
{
    const uint32_t mask = SYS_Enter_Critical();
    self->Sequence_Owner = NULL;
    SYS_Exit_Critical(mask);
}

static bool W25Q64JV_Start_Transfer(Struct_W25Q64JV *self)
{
    const osThreadId_t caller = __get_IPSR() == 0 ? osThreadGetId() : NULL;
    const uint32_t mask = SYS_Enter_Critical();
    const bool accepted = self->Initialized && !W25Q64JV_Is_Busy(self) &&
                          (self->Sequence_Owner == NULL || self->Sequence_Owner == caller);
    if (accepted)
    {
        self->Last_Fault_Sequence = self->OSPI_Manage_Object->Fault_Sequence;
        self->Busy_Timestamp = SYS_Timestamp_Get_Current_Timestamp();
        self->Busy_Flag = true;
    }
    SYS_Exit_Critical(mask);
    return accepted;
}

/**
 * @brief 在 RTOS 中启用 Quad 模式（设置 SR2 QE 位）
 *        走标准 DMA + 回调链，调用前确保 RTOS 已启动
 *
 */
void W25Q64JV_Enable_Quad_Mode(Struct_W25Q64JV *self)
{
    if (!W25Q64JV_Claim_Sequence(self))
        return;
    W25Q64JV_Enable_Quad_Mode_Claimed(self);
    W25Q64JV_Release_Sequence(self);
}

static void W25Q64JV_Enable_Quad_Mode_Claimed(Struct_W25Q64JV *self)
{
    // 发送 66h / 99h 软件复位序列。
    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_ENABLE_RESET;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return;
    }
    self->Command.Instruction = W25Q64JV_COMMAND_RESET_DEVICE;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return;
    }
    // W25Q64JV 软件复位 tRST 约 30 us。
    SYS_Timestamp_Delay_Microsecond(50);

    if (!W25Q64JV_Set_Write_Enable(self) || !W25Q64JV_Wait_Ready(self) || !self->Write_Enable_Activated_Flag || !W25Q64JV_Start_Transfer(self))
    {
        return;
    }

    // 写 SR2 后走与页编程相同的 DMA 完成和 WIP 轮询路径。
    self->OSPI_Manage_Object->Tx_Buffer[0] = 0x02;
    self->Current_Instruction = W25Q64JV_COMMAND_WRITE_STATUS_REGISTER_2;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_WRITE_STATUS_REGISTER_2;
    self->Command.DataMode = HAL_OSPI_DATA_1_LINE;
    self->Command.NbData = 1;

    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command_Transmit_Data(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), false))
    {
        return;
    }
    W25Q64JV_Wait_Ready(self);
}

/**
 * @brief OSPI 自动轮询完成回调（WIP bit 清零，操作已结束）
 *
 */
void W25Q64JV_OSPI_StatusMatchCallback(Struct_W25Q64JV *self)
{
    if (!self->Initialized || !self->Busy_Flag || self->Recovery_State == W25Q64JV_RECOVERY_DRAINING)
    {
        return;
    }
    self->Recovery_State = W25Q64JV_RECOVERY_NONE;
    self->Auto_Polling_Pending = false;
    self->Write_Enable_Activated_Flag = false;

    if (self->Current_Instruction == W25Q64JV_COMMAND_WRITE_ENABLE)
    {
        self->Write_Enable_Activated_Flag = true;
    }
    self->Busy_Flag = false;
}

/**
 * @brief OSPI 接收完成回调，登记 WIP 轮询请求
 *
 */
void W25Q64JV_OSPI_RxCallback(Struct_W25Q64JV *self)
{
    if (self->Initialized && self->Busy_Flag && self->Recovery_State == W25Q64JV_RECOVERY_NONE)
        self->Auto_Polling_Pending = true;
}

/**
 * @brief OSPI 发送完成回调，登记 WIP 轮询请求
 *
 */
void W25Q64JV_OSPI_TxCallback(Struct_W25Q64JV *self)
{
    if (self->Initialized && self->Busy_Flag && self->Recovery_State == W25Q64JV_RECOVERY_NONE)
        self->Auto_Polling_Pending = true;
}

/**
 * @brief 1ms 任务服务，续接自动轮询并检测超时
 *
 */
void W25Q64JV_TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback(Struct_W25Q64JV *self)
{
    if (!self->Initialized)
        return;

    OSPI_HandleTypeDef *bus = self->OSPI_Manage_Object->OSPI_Handler;
    uint32_t primask = SYS_Enter_Critical();
    const uint32_t faults = self->OSPI_Manage_Object->Fault_Sequence;
    const bool failed = faults != self->Last_Fault_Sequence;
    self->Last_Fault_Sequence = faults;
    if (!self->Busy_Flag)
    {
        SYS_Exit_Critical(primask);
        return;
    }
    const uint64_t now = SYS_Timestamp_Get_Current_Timestamp();
    if (self->Recovery_State != W25Q64JV_RECOVERY_DRAINING &&
        (failed || now - self->Busy_Timestamp > self->Current_Auto_Polling_Timeout))
    {
        if (self->Recovery_State == W25Q64JV_RECOVERY_NONE)
            self->Auto_Polling_Error_Count++;
        self->Recovery_State = W25Q64JV_RECOVERY_DRAINING;
        self->Write_Enable_Activated_Flag = false;
    }
    const bool draining = self->Recovery_State == W25Q64JV_RECOVERY_DRAINING;
    const bool pending = self->Auto_Polling_Pending;
    self->Auto_Polling_Pending = false;
    SYS_Exit_Critical(primask);

    if (!draining)
    {
        if (pending)
            W25Q64JV_Auto_Polling_With_Timeout(self);
        return;
    }

    const uint32_t state = HAL_OSPI_GetState(bus);
    if (state != HAL_OSPI_STATE_READY)
    {
        if (state != HAL_OSPI_STATE_ABORT)
            HAL_OSPI_Abort_IT(bus);
        return;
    }
    if (__HAL_OSPI_GET_FLAG(bus, HAL_OSPI_FLAG_BUSY) != RESET)
        return;

    // 单纯读取未改变 Flash。写擦中止后，还须等芯片本身退出忙状态。
    if (self->Current_Instruction == W25Q64JV_COMMAND_FAST_READ_QUAD_IO)
    {
        self->Recovery_State = W25Q64JV_RECOVERY_NONE;
        self->Busy_Flag = false;
        return;
    }
    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_READ_STATUS_REGISTER_1;
    self->Command.DataMode = HAL_OSPI_DATA_1_LINE;
    self->Command.NbData = 1;
    if (OSPI_Command(bus, &self->Command) != HAL_OK)
        return;
    OSPI_AutoPollingTypeDef cfg = AUTO_POLLING_DEFAULT_CONFIG;
    self->Current_Instruction = W25Q64JV_COMMAND_READ_STATUS_REGISTER_1;
    self->Busy_Timestamp = now;
    self->Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT;
    self->Recovery_State = W25Q64JV_RECOVERY_WAIT_FLASH;
    if (OSPI_Auto_Polling(bus, &cfg) != HAL_OK)
        self->Recovery_State = W25Q64JV_RECOVERY_DRAINING;
}

/**
 * @brief 带超时保护的自动轮询（读 SR1，等待 WIP=0）
 *
 */
static bool W25Q64JV_Auto_Polling_With_Timeout(Struct_W25Q64JV *self)
{
    self->OSPI_Manage_Object->Auto_Polling_Timestamp = SYS_Timestamp_Get_Current_Timestamp();
    self->Busy_Timestamp = SYS_Timestamp_Get_Current_Timestamp();

    self->Command = COMMAND_DEFAULT_CONFIG;
    self->Command.Instruction = W25Q64JV_COMMAND_READ_STATUS_REGISTER_1;
    self->Command.DataMode = HAL_OSPI_DATA_1_LINE;
    self->Command.NbData = 1;
    if (!W25Q64JV_Check_Transfer_Status(self, OSPI_Command(self->OSPI_Manage_Object->OSPI_Handler, &self->Command), true))
    {
        return false;
    }

    OSPI_AutoPollingTypeDef tmp_config = AUTO_POLLING_DEFAULT_CONFIG;
    return W25Q64JV_Check_Transfer_Status(self, OSPI_Auto_Polling(self->OSPI_Manage_Object->OSPI_Handler, &tmp_config), true);
}

void W25Q64JV_Default(Struct_W25Q64JV *self)
{
    *self = (Struct_W25Q64JV){.Command = COMMAND_DEFAULT_CONFIG,
                              .Current_Auto_Polling_Timeout = AUTOPOLLING_DEFAULT_TIMEOUT};
}

bool W25Q64JV_Init(Struct_W25Q64JV *self)
{
    return W25Q64JV_Init_Mode(self, W25Q64JV_MODE_NORMAL);
}
