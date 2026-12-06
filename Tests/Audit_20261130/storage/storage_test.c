#include "bsp_w25q64jv.h"
#include <stdio.h>
#include <string.h>

OCTOSPI_TypeDef test_octospi = {0};
uint64_t test_time_us;
uint32_t test_exception_number;
unsigned interrupt_mask;
static OSPI_HandleTypeDef handle;
static OSPI_RegularCmdTypeDef last_command;
static uint32_t abort_count;
static uint32_t poll_count;
static unsigned failures;
static unsigned id_attempts;
static unsigned bad_ids;
static HAL_StatusTypeDef mapping_status;
static unsigned mapping_calls;

static void check(bool condition, const char *description)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL %s\n", description);
        failures++;
    }
}

// The HAL owns State. Transactions change state on submission, then on the
// simulated interrupt. See stm32h7xx_hal_ospi.c:624-736, 860-929, 2315-2385.
HAL_StatusTypeDef HAL_OSPI_SetTimeout(OSPI_HandleTypeDef *bus, uint32_t timeout)
{
    bus->Timeout = timeout;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Command(OSPI_HandleTypeDef *bus, OSPI_RegularCmdTypeDef *cmd, uint32_t timeout)
{
    (void) timeout;
    if (bus->State != HAL_OSPI_STATE_READY)
    {
        bus->ErrorCode = HAL_OSPI_ERROR_INVALID_SEQUENCE;
        return HAL_ERROR;
    }
    last_command = *cmd;
    bus->ErrorCode = HAL_OSPI_ERROR_NONE;
    if (cmd->DataMode != HAL_OSPI_DATA_NONE)
        bus->State = HAL_OSPI_STATE_CMD_CFG;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Receive(OSPI_HandleTypeDef *bus, uint8_t *dest, uint32_t timeout)
{
    (void) timeout;
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || last_command.Instruction != W25Q64JV_COMMAND_JEDEC_ID)
        return HAL_ERROR;
    check(last_command.NbData == 3U, "JEDEC read uses exactly three bytes");
    ++id_attempts;
    const uint8_t id[] = {0xef, 0x40, id_attempts <= bad_ids ? 0x16 : 0x17};
    memcpy(dest, id, sizeof(id));
    bus->State = HAL_OSPI_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Receive_DMA(OSPI_HandleTypeDef *bus, uint8_t *dest)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || dest != OSPI2_Manage_Object.Rx_Buffer)
        return HAL_ERROR;
    bus->State = HAL_OSPI_STATE_BUSY_RX;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Transmit_DMA(OSPI_HandleTypeDef *bus, uint8_t *data)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || data != OSPI2_Manage_Object.Tx_Buffer)
        return HAL_ERROR;
    bus->State = HAL_OSPI_STATE_BUSY_TX;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_AutoPolling_IT(OSPI_HandleTypeDef *bus, OSPI_AutoPollingTypeDef *cfg)
{
    if (bus->State != HAL_OSPI_STATE_CMD_CFG || last_command.Instruction != W25Q64JV_COMMAND_READ_STATUS_REGISTER_1 ||
        cfg->AutomaticStop != HAL_OSPI_AUTOMATIC_STOP_ENABLE)
        return HAL_ERROR;
    poll_count++;
    bus->State = HAL_OSPI_STATE_BUSY_AUTO_POLLING;
    test_octospi.SR = OCTOSPI_SR_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_Abort_IT(OSPI_HandleTypeDef *bus)
{
    if (bus->State == HAL_OSPI_STATE_READY || bus->State == HAL_OSPI_STATE_ABORT)
        return HAL_ERROR;
    abort_count++;
    bus->State = HAL_OSPI_STATE_ABORT;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_OSPI_MemoryMapped(OSPI_HandleTypeDef *bus, OSPI_MemoryMappedTypeDef *cfg)
{
    check(bus == &handle && cfg != NULL &&
              last_command.Instruction == W25Q64JV_COMMAND_FAST_READ_QUAD_IO &&
              last_command.AddressMode == HAL_OSPI_ADDRESS_4_LINES &&
              last_command.DataMode == HAL_OSPI_DATA_4_LINES && last_command.DummyCycles == 6,
          "quad memory mapping uses the expected read command");
    ++mapping_calls;
    return mapping_status;
}
uint32_t HAL_OSPI_GetState(const OSPI_HandleTypeDef *bus)
{
    return bus->State;
}
uint32_t HAL_OSPI_GetError(const OSPI_HandleTypeDef *bus)
{
    return bus->ErrorCode;
}
__attribute__((weak)) void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *bus)
{
    (void) bus;
}
__attribute__((weak)) void HAL_OSPI_AbortCpltCallback(OSPI_HandleTypeDef *bus)
{
    (void) bus;
}

static void (*after_delay)(void);
static int task_a, task_b;
static osThreadId_t current_task = &task_a;

osThreadId_t osThreadGetId(void)
{
    return current_task;
}
osStatus_t osDelay(uint32_t ticks)
{
    test_time_us += 1000 * ticks;
    if (after_delay != NULL)
        after_delay();
    return osOK;
}
uint32_t osKernelGetTickCount(void)
{
    return (uint32_t) (test_time_us / 1000);
}
uint32_t osKernelGetTickFreq(void)
{
    return 1000;
}

static void on_status(void)
{
    W25Q64JV_OSPI_StatusMatchCallback(&BSP_W25Q64JV);
}
static void on_read(uint8_t *buffer)
{
    (void) buffer;
    W25Q64JV_OSPI_RxCallback(&BSP_W25Q64JV);
}
static void on_write(uint8_t *buffer)
{
    (void) buffer;
    W25Q64JV_OSPI_TxCallback(&BSP_W25Q64JV);
}
static void service(void)
{
    W25Q64JV_TIM_1ms_AutoPollingTimeout_PeriodElapsedCallback(&BSP_W25Q64JV);
}

static void terminal(void)
{
    handle.State = HAL_OSPI_STATE_READY;
    test_octospi.SR = 0;
}

static void finish_poll(void)
{
    check(handle.State == HAL_OSPI_STATE_BUSY_AUTO_POLLING, "status match belongs to an active poll");
    terminal();
    HAL_OSPI_StatusMatchCallback(&handle);
}

static void init_device(void)
{
    test_time_us = 1000;
    handle.Instance = OCTOSPI2;
    handle.ErrorCode = HAL_OSPI_ERROR_NONE;
    terminal();
    abort_count = 0;
    poll_count = 0;
    OSPI_Init(&handle, on_status, on_read, on_write);
    check(W25Q64JV_Init(&BSP_W25Q64JV), "valid JEDEC ID accepted");
}

static void init_boundaries(void)
{
    init_device();
    Struct_W25Q64JV flash = {0};
    id_attempts = 0;
    bad_ids = 5;
    check(!W25Q64JV_Init(&flash) && !W25Q64JV_Is_Initialized(&flash) && id_attempts == 5,
          "wrong JEDEC capacity rejected after five reads");
    id_attempts = 0;
    bad_ids = 4;
    mapping_status = HAL_ERROR;
    check(!W25Q64JV_Init_Mode(&flash, W25Q64JV_MODE_MEMORY_MAPPED) &&
              !W25Q64JV_Is_Initialized(&flash) && id_attempts == 5 && mapping_calls == 1,
          "mapping error propagates after valid fifth JEDEC reply");
    terminal();
    bad_ids = 0;
    mapping_status = HAL_OK;
    check(W25Q64JV_Init_Mode(&flash, W25Q64JV_MODE_MEMORY_MAPPED) &&
              W25Q64JV_Is_Initialized(&flash) && mapping_calls == 2,
          "mapping can be retried");
}

static void normal_io(void)
{
    init_device();
    check(!W25Q64JV_Get_Buffer(&BSP_W25Q64JV, W25Q64JV_FLASH_SIZE - 1, 2), "rejects read crossing end of chip");
    check(!W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 0, 0), "rejects empty DMA request");
    check(W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 0, OSPI_BUFFER_SIZE), "accepts full receive buffer");
    check(!W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 8, 1), "rejects second transfer while DMA is active");
    terminal();
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    check(!W25Q64JV_Is_Ready(&BSP_W25Q64JV), "read retains ownership while waiting for status");
    finish_poll();
    check(W25Q64JV_Is_Ready(&BSP_W25Q64JV), "read releases after status match");
    const uint8_t value[] = {0x12, 0x34};
    check(!W25Q64JV_Set_Buffer(&BSP_W25Q64JV, value, 0, 2), "page program requires write enable");
    check(W25Q64JV_Set_Write_Enable(&BSP_W25Q64JV), "write enable accepted");
    finish_poll();
    check(!W25Q64JV_Set_Buffer(&BSP_W25Q64JV, value, 255, 2), "rejects program crossing page boundary");
    check(W25Q64JV_Set_Buffer(&BSP_W25Q64JV, value, 254, 2), "accepts last two bytes of page");
    check(memcmp(OSPI2_Manage_Object.Tx_Buffer, value, 2) == 0, "DMA buffer owns page payload");
    terminal();
    HAL_OSPI_TxCpltCallback(&handle);
    service();
    finish_poll();
    check(W25Q64JV_Is_Ready(&BSP_W25Q64JV), "program releases after status match");
}

static void terminal_error(bool strict)
{
    init_device();
    const uint32_t before = W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV);
    check(W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 0, 1), "DMA read accepted before transfer error");
    terminal();
    handle.ErrorCode = HAL_OSPI_ERROR_DMA;
    HAL_OSPI_ErrorCallback(&handle);
    service();
    const uint32_t delta = W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV) - before;
    const bool ready = W25Q64JV_Is_Ready(&BSP_W25Q64JV);
    printf("DMA error: ready=%d, new errors=%u\n", (int) ready, (unsigned) delta);
    if (strict)
        check(ready && delta == 1, "failed read is reported once at next service");
}

static void read_timeout(bool strict)
{
    init_device();
    const uint32_t before = W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV);
    check(W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 48, 2), "DMA read accepted before timeout");
    test_time_us += 5000000;
    service();
    check(!W25Q64JV_Is_Ready(&BSP_W25Q64JV), "transfer still owned at exact timeout");
    test_time_us++;
    service();
    const bool ready = W25Q64JV_Is_Ready(&BSP_W25Q64JV);
    const bool retry = W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 64, 1);
    printf("timeout: ready=%d, abort requests=%u, next read accepted=%d\n",
           (int) ready, (unsigned) abort_count, (int) retry);
    check(!retry, "second read cannot start while controller is still active");
    if (strict)
        check(!ready && abort_count == 1, "timeout keeps ownership and initiates one hardware abort");
    // A previously latched completion notification is delivered before recovery ends.
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    check(poll_count == 0, "late DMA completion cannot submit a status read");
    if (strict && abort_count == 1)
    {
        check(!W25Q64JV_Is_Ready(&BSP_W25Q64JV), "awaits the abort terminal event");
        terminal();
        HAL_OSPI_AbortCpltCallback(&handle);
        service();
        check(W25Q64JV_Is_Ready(&BSP_W25Q64JV), "accepts ownership only after confirmed abort");
        check(W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV) == before + 1, "counts timeout exactly once");
        check(W25Q64JV_Get_Buffer(&BSP_W25Q64JV, 64, 1), "a new read starts after recovery");
    }
}

static void write_poll_timeout(bool strict)
{
    init_device();
    const uint32_t before = W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV);
    const uint8_t value = 0xb6;
    check(W25Q64JV_Set_Write_Enable(&BSP_W25Q64JV), "enables page program before fault");
    finish_poll();
    check(W25Q64JV_Set_Buffer(&BSP_W25Q64JV, &value, 0, 1), "starts page programming");
    terminal();
    HAL_OSPI_TxCpltCallback(&handle);
    service();
    check(handle.State == HAL_OSPI_STATE_BUSY_AUTO_POLLING, "chip busy polling has started");
    test_time_us += 5000001;
    service();
    // Deliver a delayed upper-layer status notification during the abort window.
    HAL_OSPI_StatusMatchCallback(&handle);
    if (strict)
        check(!W25Q64JV_Is_Ready(&BSP_W25Q64JV) && abort_count == 1, "stale status callback cannot end recovery");
    if (abort_count == 1)
    {
        terminal();
        HAL_OSPI_AbortCpltCallback(&handle);
        service();
        check(!W25Q64JV_Is_Ready(&BSP_W25Q64JV), "controller termination alone does not complete flash programming");
        finish_poll();
        check(W25Q64JV_Is_Ready(&BSP_W25Q64JV), "chip is reusable after WIP clears");
        check(W25Q64JV_Get_Auto_Polling_Error_Count(&BSP_W25Q64JV) == before + 1, "failed programming counted once");
        check(!W25Q64JV_Set_Buffer(&BSP_W25Q64JV, &value, 0, 1), "new programming requires fresh write enable");
    }
}

static bool second_accepted;
static uint8_t second_value;

static void finish_read(void)
{
    check(handle.State == HAL_OSPI_STATE_BUSY_RX, "a read DMA is active at the scheduling point");
    OSPI2_Manage_Object.Rx_Buffer[0] = (uint8_t) last_command.Address;
    terminal();
    HAL_OSPI_RxCpltCallback(&handle);
    service();
    finish_poll();
}

static void schedule_reader_b(void)
{
    // A is asleep in Wait_Ready. Its status interrupt fires, then B runs
    // before A can resume and copy the completed chunk.
    finish_read();
    current_task = &task_b;
    after_delay = finish_read;
    second_accepted = W25Q64JV_Read_Data(&BSP_W25Q64JV, &second_value, 0x72, 1);
    current_task = &task_a;
    after_delay = NULL;
}

static void read_ownership(bool strict)
{
    init_device();
    uint8_t first_value = 0;
    second_value = 0;
    after_delay = schedule_reader_b;
    const bool first_accepted = W25Q64JV_Read_Data(&BSP_W25Q64JV, &first_value, 0x31, 1);
    after_delay = NULL;
    printf("read ownership: A ok=%d, A byte=0x%02x, B ok=%d, B byte=0x%02x\n",
           (int) first_accepted, (unsigned) first_value, (int) second_accepted, (unsigned) second_value);
    check(first_accepted, "A completes the accepted read");
    if (second_accepted)
        check(second_value == 0x72, "B receives its requested byte when admitted");
    if (strict)
        check(first_value == 0x31, "A receives the byte from its own address");
    current_task = &task_b;
    after_delay = finish_read;
    check(W25Q64JV_Read_Data(&BSP_W25Q64JV, &second_value, 0x72, 1) && second_value == 0x72,
          "B can read after A returns");
    after_delay = NULL;
    current_task = &task_a;
}

int main(int argc, char **argv)
{
    const bool strict = argc == 2 && strcmp(argv[1], "--strict") == 0;
    const bool recovery = strict || (argc == 2 && strcmp(argv[1], "--strict-recovery") == 0);
    const bool ownership = strict || (argc == 2 && strcmp(argv[1], "--strict-ownership") == 0);
    if (argc != 1 && !(recovery || ownership))
        return 2;
    init_boundaries();
    normal_io();
    if (!ownership || recovery)
    {
        terminal_error(recovery);
        read_timeout(recovery);
        write_poll_timeout(recovery);
    }
    if (!recovery || ownership)
        read_ownership(ownership);
    return failures == 0 ? 0 : 1;
}
