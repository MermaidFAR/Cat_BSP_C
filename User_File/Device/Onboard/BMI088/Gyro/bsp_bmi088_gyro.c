/**
 * @file bsp_bmi088_gyro.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之陀螺仪
 * @version 0.1
 * @date 2025-08-19 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088_gyro.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

static const float BMI088_GYRO_OUTLIER_ABSOLUTE_THRESHOLD = 32.0f;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

#define BMI088_GYRO_READ_MASK (0x80)
#define BMI088_GYRO_INIT_INSTRUCTION_NUM (8)
#define BMI088_GYRO_RANGE (BMI088_GYRO_RANGE_2000DPS)
static const uint8_t BMI088_GYRO_REGISTER_CONFIG[8][2] = {
    // 设置陀螺仪量程
    {offsetof(Struct_BMI088_Gyro_Register, GYRO_RANGE_RW), BMI088_GYRO_RANGE},
    // 设置陀螺仪反馈频率为2000Hz, 带宽为230Hz, bit7只读且恒为1
    {offsetof(Struct_BMI088_Gyro_Register, GYRO_BANDWODTH_RW), 0x01 | 0x80},
    // INT3推挽高有效, 与MCU上升沿EXTI配置一致
    {offsetof(Struct_BMI088_Gyro_Register, INT3_INT4_IO_CONF_RW), 0x0d},
    // 数据就绪中断映射到INT3, 每帧驱动FIFO读取
    {offsetof(Struct_BMI088_Gyro_Register, INT3_INT4_IO_MAP_RW), 0x01},
    // FIFO watermark 阈值置 0（未启用 watermark 中断，改由数据就绪中断驱动读取）
    {offsetof(Struct_BMI088_Gyro_Register, FIFO_CONFIG_0_RW), 0x00},
    // FIFO stream模式, 满时保留最新99帧
    {offsetof(Struct_BMI088_Gyro_Register, FIFO_CONFIG_1_RW), 0x80},
    // 保持禁用 FIFO watermark 中断（bit3 为手册保留位，需写 1）
    {offsetof(Struct_BMI088_Gyro_Register, FIFO_WM_EN_RW), 0x08},
    // 使能数据就绪中断
    {offsetof(Struct_BMI088_Gyro_Register, GYRO_INT_CTRL_RW), 0x80},
};
#define BMI088_GYRO_FIFO_WATERMARK_FRAME_COUNT (1U)
#define BMI088_GYRO_FIFO_FRAME_SIZE (6U)
#define BMI088_GYRO_FIFO_MAX_READ_FRAME_COUNT ((SPI_BUFFER_SIZE - 1U) / BMI088_GYRO_FIFO_FRAME_SIZE)
#define BMI088_GYRO_NOMINAL_SAMPLE_PERIOD_US (500.0f)
#define BMI088_GYRO_MIN_SAMPLE_PERIOD_US (450.0f)
#define BMI088_GYRO_MAX_SAMPLE_PERIOD_US (550.0f)
_Static_assert(sizeof(Struct_BMI088_Gyro_Sample) == 32U, "BMI088 gyro sample ABI changed");

void BMI088_Gyro_Default(Struct_BMI088_Gyro *self)
{
    memset(self, 0, sizeof(*self));
    self->Valid_Flag = true;
    self->FIFO_Sample_Period_Us = BMI088_GYRO_NOMINAL_SAMPLE_PERIOD_US;
    self->FIFO_Batch_Sample_Period_Us = BMI088_GYRO_NOMINAL_SAMPLE_PERIOD_US;
}

static bool BMI088_Gyro_Check_Chip_Id(const Struct_BMI088_Gyro *self, uint8_t Max_Attempts);
static Struct_Vec3_f32 BMI088_Gyro_Decode_Gyro_Frame(const uint8_t *frame);
static bool BMI088_Gyro_Enqueue_Sample(Struct_BMI088_Gyro *self, Struct_Vec3_f32 gyro,
                                       uint64_t timestamp_us,
                                       bool valid);
static uint8_t BMI088_Gyro_Read_Single_Register(const Struct_BMI088_Gyro *self, uint8_t Register_Address);
static uint8_t BMI088_Gyro_Write_Single_Register(const Struct_BMI088_Gyro *self, uint8_t Register_Address, const uint8_t *Tx_Data_Buffer);

uint32_t BMI088_Gyro_Get_Outlier_Counter(const Struct_BMI088_Gyro *self)
{
    return (self->Outlier_Counter);
}

void BMI088_Gyro_Notify_FIFO_Interrupt(Struct_BMI088_Gyro *self, uint64_t timestamp_us)
{
    self->FIFO_Last_Interrupt_Timestamp_Us = timestamp_us;
    self->FIFO_Interrupt_Count++;
}

bool BMI088_Gyro_Pop_Sample(Struct_BMI088_Gyro *self, Struct_BMI088_Gyro_Sample *sample)
{
    const uint16_t tail = self->Sample_Queue_Tail;
    __DMB();
    if (tail == self->Sample_Queue_Head)
    {
        return false;
    }

    *sample = self->Sample_Queue[tail];
    __DMB();
    self->Sample_Queue_Tail = (uint16_t) ((tail + 1U) &
                                          BMI088_GYRO_SAMPLE_QUEUE_MASK);
    self->Sample_Queue_Consume_Count++;
    return true;
}

static bool BMI088_Gyro_Check_Chip_Id(const Struct_BMI088_Gyro *self, uint8_t Max_Attempts)
{
    const uint8_t chip_id_address = offsetof(Struct_BMI088_Gyro_Register, GYRO_CHIP_ID_RO);
    for (uint32_t attempt = 0; attempt < Max_Attempts; attempt++)
    {
        if (BMI088_Gyro_Read_Single_Register(self, chip_id_address) == HAL_OK && self->Register.GYRO_CHIP_ID_RO == 0x0f)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief 初始化 BMI088 陀螺仪与 FIFO。
 */
bool BMI088_Gyro_Init(Struct_BMI088_Gyro *self)
{
    const uint8_t max_attempts = 5;
    if (self->SPI_Manage_Object == NULL)
        self->Valid_Flag = true;
    // 绑定SPI
    self->SPI_Manage_Object = &SPI2_Manage_Object;

    // 绑定片选
    self->CS_GPIO_Port = BMI088_GYRO__SPI_CS_GPIO_Port;
    self->CS_Pin = BMI088_GYRO__SPI_CS_Pin;
    self->Activate_Pin_State = GPIO_PIN_RESET;

    self->Sample_Queue_Head = 0U;
    self->Sample_Queue_Tail = 0U;
    self->Sample_Queue_High_Watermark = 0U;
    self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
    self->FIFO_Pending_Frame_Count = 0U;
    self->FIFO_Requested_Frame_Count = 0U;
    self->FIFO_Batch_Total_Frame_Count = 0U;
    self->FIFO_Batch_Processed_Frame_Count = 0U;
    self->FIFO_Previous_Batch_Frame_Count = 0U;
    self->FIFO_Batch_Anchor_Timestamp_Us = 0U;
    self->FIFO_Previous_Anchor_Timestamp_Us = 0U;
    self->FIFO_Last_Interrupt_Timestamp_Us = 0U;
    self->FIFO_Last_Handled_Interrupt_Timestamp_Us = 0U;
    self->FIFO_Last_Enqueued_Timestamp_Us = 0U;
    self->FIFO_Sample_Period_Us = BMI088_GYRO_NOMINAL_SAMPLE_PERIOD_US;
    self->FIFO_Batch_Sample_Period_Us = BMI088_GYRO_NOMINAL_SAMPLE_PERIOD_US;
    self->FIFO_Overrun_Latched = false;
    self->FIFO_Sample_Sequence = 0U;
    self->FIFO_Interrupt_Count = 0U;
    self->FIFO_Status_Read_Count = 0U;
    self->FIFO_Frame_Read_Count = 0U;
    self->FIFO_Overrun_Count = 0U;
    self->FIFO_Spurious_Interrupt_Count = 0U;
    self->FIFO_Followup_Request_Count = 0U;
    self->Sample_Queue_Enqueue_Count = 0U;
    self->Sample_Queue_Consume_Count = 0U;
    self->Sample_Queue_Drop_Count = 0U;
    self->Outlier_Counter = 0U;

    // BMI088 手册 5.5.8 规定软复位后等待 30 ms。
    const uint8_t reset = 0xb6;
    if (!BMI088_Gyro_Check_Chip_Id(self, max_attempts) ||
        BMI088_Gyro_Write_Single_Register(self, offsetof(Struct_BMI088_Gyro_Register, GYRO_SOFTRESET_WO), &reset) != HAL_OK)
    {
        return false;
    }
    SYS_Timestamp_Delay_Millisecond(30);
    if (!BMI088_Gyro_Check_Chip_Id(self, max_attempts))
    {
        return false;
    }

    const uint8_t *register_bytes = (const uint8_t *) &self->Register;
    for (uint32_t i = 0; i < BMI088_GYRO_INIT_INSTRUCTION_NUM; i++)
    {
        const uint8_t address = BMI088_GYRO_REGISTER_CONFIG[i][0];
        const uint8_t value = BMI088_GYRO_REGISTER_CONFIG[i][1];
        const uint32_t write_delay_us = 2U;
        bool configured = false;
        for (uint8_t attempt = 0; attempt < max_attempts && !configured; attempt++)
        {
            if (BMI088_Gyro_Write_Single_Register(self, address, &value) == HAL_OK)
            {
                SYS_Timestamp_Delay_Microsecond(write_delay_us);
                configured = BMI088_Gyro_Read_Single_Register(self, address) == HAL_OK &&
                             register_bytes[address] == value;
            }
        }
        if (!configured)
        {
            return false;
        }
    }

    return true;
}

void BMI088_Gyro_Start_FIFO_Acquisition(Struct_BMI088_Gyro *self)
{
    // 全局初始化结束时清空启动阶段积累的旧数据。
    const uint8_t fifo_stream_mode = 0x80U;
    BMI088_Gyro_Write_Single_Register(self,
                                      offsetof(Struct_BMI088_Gyro_Register, FIFO_CONFIG_1_RW),
                                      &fifo_stream_mode);
    SYS_Timestamp_Delay_Microsecond(2);
}

/**
 * @brief 处理陀螺仪 SPI 接收结果，包括 FIFO 状态和样本数据。
 */
uint8_t BMI088_Gyro_SPI_RxCallback(Struct_BMI088_Gyro *self, uint64_t ready_timestamp_us)
{
    const uint8_t spi_init_address =
        self->SPI_Manage_Object->Tx_Buffer[0] & ~BMI088_GYRO_READ_MASK;

    if (spi_init_address == offsetof(Struct_BMI088_Gyro_Register, FIFO_STATUS_RO))
    {
        if (self->SPI_Manage_Object->Rx_Buffer_Length != 1U)
        {
            return BMI088_GYRO_SPI_RESULT_NONE;
        }

        self->Register.FIFO_STATUS_RO = self->SPI_Manage_Object->Rx_Buffer[1];
        self->FIFO_Status_Read_Count++;
        const bool overrun = (self->Register.FIFO_STATUS_RO & 0x80U) != 0U;
        const uint8_t frame_count = self->Register.FIFO_STATUS_RO & 0x7fU;
        if (overrun)
        {
            if (!self->FIFO_Overrun_Latched)
            {
                self->FIFO_Overrun_Latched = true;
                self->FIFO_Overrun_Count++;
            }
        }
        else
        {
            // 溢出状态消除后解除锁存，确保后续新的 FIFO 溢出可再次计数告警。
            self->FIFO_Overrun_Latched = false;
        }

        const bool from_interrupt =
            ready_timestamp_us != 0U &&
            ready_timestamp_us == self->FIFO_Last_Interrupt_Timestamp_Us &&
            ready_timestamp_us != self->FIFO_Last_Handled_Interrupt_Timestamp_Us;
        if (from_interrupt)
        {
            self->FIFO_Last_Handled_Interrupt_Timestamp_Us = ready_timestamp_us;
        }

        if (frame_count < BMI088_GYRO_FIFO_WATERMARK_FRAME_COUNT && !overrun)
        {
            if (from_interrupt)
            {
                self->FIFO_Spurious_Interrupt_Count++;
            }
            self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
            return BMI088_GYRO_SPI_RESULT_NONE;
        }
        if (frame_count == 0U)
        {
            self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
            return BMI088_GYRO_SPI_RESULT_NONE;
        }

        // 用相邻批次的锚点时间差和上一批帧数估算周期，只吸收接近名义周期的结果。
        if (self->FIFO_Previous_Anchor_Timestamp_Us != 0U &&
            self->FIFO_Previous_Batch_Frame_Count != 0U &&
            ready_timestamp_us > self->FIFO_Previous_Anchor_Timestamp_Us)
        {
            const float estimated_period_us =
                (float) (ready_timestamp_us -
                         self->FIFO_Previous_Anchor_Timestamp_Us) /
                (float) self->FIFO_Previous_Batch_Frame_Count;
            if (estimated_period_us >= BMI088_GYRO_MIN_SAMPLE_PERIOD_US &&
                estimated_period_us <= BMI088_GYRO_MAX_SAMPLE_PERIOD_US)
            {
                self->FIFO_Sample_Period_Us =
                    0.875f * self->FIFO_Sample_Period_Us +
                    0.125f * estimated_period_us;
            }
        }

        self->FIFO_Batch_Total_Frame_Count = frame_count;
        self->FIFO_Batch_Processed_Frame_Count = 0U;
        self->FIFO_Batch_Anchor_Timestamp_Us = ready_timestamp_us;
        self->FIFO_Batch_Sample_Period_Us = self->FIFO_Sample_Period_Us;
        if (!from_interrupt && self->FIFO_Last_Enqueued_Timestamp_Us != 0U &&
            ready_timestamp_us > self->FIFO_Last_Enqueued_Timestamp_Us)
        {
            const float batch_period_us =
                (float) (ready_timestamp_us -
                         self->FIFO_Last_Enqueued_Timestamp_Us) /
                (float) frame_count;
            if (batch_period_us >= 250.0f && batch_period_us <= 750.0f)
            {
                self->FIFO_Batch_Sample_Period_Us = batch_period_us;
            }
        }
        self->FIFO_Pending_Frame_Count =
            frame_count > BMI088_GYRO_FIFO_MAX_READ_FRAME_COUNT
                ? BMI088_GYRO_FIFO_MAX_READ_FRAME_COUNT
                : frame_count;
        self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_DATA;
        self->FIFO_Followup_Request_Count++;
        return BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED;
    }

    if (spi_init_address == offsetof(Struct_BMI088_Gyro_Register, FIFO_DATA_RO))
    {
        const uint16_t expected_length =
            (uint16_t) self->FIFO_Requested_Frame_Count *
            BMI088_GYRO_FIFO_FRAME_SIZE;
        if (self->FIFO_Requested_Frame_Count == 0U ||
            self->SPI_Manage_Object->Rx_Buffer_Length != expected_length)
        {
            self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
            return BMI088_GYRO_SPI_RESULT_NONE;
        }

        uint8_t result = BMI088_GYRO_SPI_RESULT_NONE;
        for (uint8_t i = 0U; i < self->FIFO_Requested_Frame_Count; i++)
        {
            const uint8_t *frame =
                &self->SPI_Manage_Object->Rx_Buffer[1U +
                                                    (uint16_t) i *
                                                        BMI088_GYRO_FIFO_FRAME_SIZE];
            const Struct_Vec3_f32 gyro = BMI088_Gyro_Decode_Gyro_Frame(frame);
            const bool outlier =
                fabsf(gyro.Data[0]) >= BMI088_GYRO_OUTLIER_ABSOLUTE_THRESHOLD ||
                fabsf(gyro.Data[1]) >= BMI088_GYRO_OUTLIER_ABSOLUTE_THRESHOLD ||
                fabsf(gyro.Data[2]) >= BMI088_GYRO_OUTLIER_ABSOLUTE_THRESHOLD;
            const bool valid = !outlier;
            if (outlier)
            {
                self->Outlier_Counter++;
            }

            self->Vector_Raw_Gyro = gyro;
            self->Valid_Flag = valid;

            // 批次锚点对应最后一帧，分段读取时也按帧在整批中的位置回推时间。
            const uint8_t anchor_frame_index =
                self->FIFO_Batch_Total_Frame_Count - 1U;
            const int32_t frame_offset =
                (int32_t) self->FIFO_Batch_Processed_Frame_Count + i -
                (int32_t) anchor_frame_index;
            const float timestamp_offset_f =
                (float) frame_offset *
                self->FIFO_Batch_Sample_Period_Us;
            const int64_t timestamp_offset_us = (int64_t) (timestamp_offset_f + (timestamp_offset_f >= 0.0f ? 0.5f : -0.5f));
            uint64_t sample_timestamp_us = self->FIFO_Batch_Anchor_Timestamp_Us;
            if (timestamp_offset_us >= 0)
            {
                sample_timestamp_us += (uint64_t) timestamp_offset_us;
            }
            else
            {
                const uint64_t offset = (uint64_t) -timestamp_offset_us;
                sample_timestamp_us = sample_timestamp_us > offset
                                          ? sample_timestamp_us - offset
                                          : 1U;
            }

            if (self->FIFO_Last_Enqueued_Timestamp_Us != 0U &&
                sample_timestamp_us <= self->FIFO_Last_Enqueued_Timestamp_Us)
            {
                // 回推时间重叠时保证入队时间递增，各批次分别使用自己的时间锚点。
                sample_timestamp_us = self->FIFO_Last_Enqueued_Timestamp_Us + 1U;
            }

            if (BMI088_Gyro_Enqueue_Sample(self, gyro, sample_timestamp_us, valid))
            {
                self->FIFO_Last_Enqueued_Timestamp_Us = sample_timestamp_us;
                result |= BMI088_GYRO_SPI_RESULT_SAMPLES_QUEUED;
            }
        }

        self->FIFO_Frame_Read_Count += self->FIFO_Requested_Frame_Count;
        self->FIFO_Batch_Processed_Frame_Count += self->FIFO_Requested_Frame_Count;
        const uint8_t remaining =
            self->FIFO_Batch_Total_Frame_Count - self->FIFO_Batch_Processed_Frame_Count;
        if (remaining != 0U)
        {
            self->FIFO_Pending_Frame_Count =
                remaining > BMI088_GYRO_FIFO_MAX_READ_FRAME_COUNT
                    ? BMI088_GYRO_FIFO_MAX_READ_FRAME_COUNT
                    : remaining;
            self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_DATA;
            self->FIFO_Followup_Request_Count++;
            result |= BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED;
        }
        else
        {
            self->FIFO_Previous_Anchor_Timestamp_Us = self->FIFO_Batch_Anchor_Timestamp_Us;
            self->FIFO_Previous_Batch_Frame_Count = self->FIFO_Batch_Total_Frame_Count;
            self->FIFO_Batch_Total_Frame_Count = 0U;
            self->FIFO_Batch_Processed_Frame_Count = 0U;
            self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
        }
        return result;
    }

    memcpy((uint8_t *) (&self->Register) + spi_init_address, &self->SPI_Manage_Object->Rx_Buffer[1], self->SPI_Manage_Object->Rx_Buffer_Length);
    return BMI088_GYRO_SPI_RESULT_NONE;
}

/**
 * @brief 发起陀螺仪 FIFO 状态或数据的 SPI 读取。
 */
uint8_t BMI088_Gyro_SPI_Request_Gyro(Struct_BMI088_Gyro *self)
{
    uint8_t register_address =
        offsetof(Struct_BMI088_Gyro_Register, FIFO_STATUS_RO);
    uint16_t rx_length = 1U;
    if (self->FIFO_Request == BMI088_GYRO_FIFO_REQUEST_DATA)
    {
        register_address = offsetof(Struct_BMI088_Gyro_Register, FIFO_DATA_RO);
        self->FIFO_Requested_Frame_Count = self->FIFO_Pending_Frame_Count;
        rx_length = (uint16_t) self->FIFO_Requested_Frame_Count *
                    BMI088_GYRO_FIFO_FRAME_SIZE;
    }
    const uint8_t tx_data[1] = {
        (uint8_t) (register_address | BMI088_GYRO_READ_MASK)};

    const uint8_t status = SPI_Transmit_Receive_Data(
        self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
        self->Activate_Pin_State, tx_data, 1U, rx_length, false);
    if (status != HAL_OK && self->FIFO_Request == BMI088_GYRO_FIFO_REQUEST_DATA)
    {
        self->FIFO_Requested_Frame_Count = 0U;
    }
    return status;
}

static Struct_Vec3_f32 BMI088_Gyro_Decode_Gyro_Frame(const uint8_t *frame)
{
    Struct_Vec3_f32 gyro;
    const int16_t raw_x = (int16_t) ((uint16_t) frame[0] |
                                     ((uint16_t) frame[1] << 8U));
    const int16_t raw_y = (int16_t) ((uint16_t) frame[2] |
                                     ((uint16_t) frame[3] << 8U));
    const int16_t raw_z = (int16_t) ((uint16_t) frame[4] |
                                     ((uint16_t) frame[5] << 8U));
    const float scale = (float) (1U << (4U - BMI088_GYRO_RANGE)) *
                        125.0f * BASIC_MATH_DEG_TO_RAD / 32768.0f;
    gyro.Data[0] = (float) raw_x * scale;
    gyro.Data[1] = (float) raw_y * scale;
    gyro.Data[2] = (float) raw_z * scale;
    return gyro;
}

static bool BMI088_Gyro_Enqueue_Sample(Struct_BMI088_Gyro *self, Struct_Vec3_f32 gyro,
                                       uint64_t timestamp_us,
                                       bool valid)
{
    const uint32_t sequence = ++self->FIFO_Sample_Sequence;
    const uint16_t head = self->Sample_Queue_Head;
    const uint16_t next_head = (uint16_t) ((head + 1U) & BMI088_GYRO_SAMPLE_QUEUE_MASK);
    if (next_head == self->Sample_Queue_Tail)
    {
        self->Sample_Queue_Drop_Count++;
        return false;
    }

    Struct_BMI088_Gyro_Sample *sample = &self->Sample_Queue[head];
    sample->Timestamp_Us = timestamp_us;
    sample->Gyro_Rad_S[0] = gyro.Data[0];
    sample->Gyro_Rad_S[1] = gyro.Data[1];
    sample->Gyro_Rad_S[2] = gyro.Data[2];
    sample->Sequence = sequence;
    sample->Valid = valid ? 1U : 0U;
    sample->Reserved[0] = 0U;
    sample->Reserved[1] = 0U;
    sample->Reserved[2] = 0U;
    // 完成中断写完样本再发布队头，解算任务据此读取完整数据。
    __DMB();
    self->Sample_Queue_Head = next_head;
    self->Sample_Queue_Enqueue_Count++;

    const uint16_t depth = BMI088_Gyro_Get_Queue_Depth(self);
    if (depth > self->Sample_Queue_High_Watermark)
    {
        self->Sample_Queue_High_Watermark = depth;
    }
    return true;
}

/**
 * @brief 阻塞读取单个寄存器，由 SPI 接收回调填充寄存器缓存
 *
 * @param Register_Address 寄存器地址
 */
static uint8_t BMI088_Gyro_Read_Single_Register(const Struct_BMI088_Gyro *self, uint8_t Register_Address)
{
    const uint8_t tx_data[1] = {(uint8_t) (Register_Address | BMI088_GYRO_READ_MASK)};

    return SPI_Transmit_Receive_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                                     self->Activate_Pin_State, tx_data, 1, 1, true);
}

/**
 * @brief 写入单个寄存器
 *
 * @param Register_Address 寄存器地址
 * @param Tx_Data_Buffer 发送数据缓冲区
 */
static uint8_t BMI088_Gyro_Write_Single_Register(const Struct_BMI088_Gyro *self, uint8_t Register_Address, const uint8_t *Tx_Data_Buffer)
{
    const uint8_t tx_data[2] = {Register_Address, Tx_Data_Buffer[0]};

    return SPI_Transmit_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                             self->Activate_Pin_State, tx_data, sizeof(tx_data), true);
}
