/**
 * @file bsp_bmi088_accel.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之加速度计, 内含加热电阻
 * @version 0.1
 * @date 2025-08-14 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088_accel.h"
#include "bsp_power.h"
#include "sys_critical.h"
#include "tim.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

const float GRAVITY_ACCELERATION = 9.8015f;
static const float BMI088_TEMPERATURE_MIN = -40.0f;
static const float BMI088_TEMPERATURE_MAX = 85.0f;
static const float BMI088_TEMPERATURE_MAX_STEP = 5.0f;

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

#define BMI088_ACCEL_READ_MASK (0x80)
#define BMI088_ACCEL_SPI_RX_RESERVED (1)
#define BMI088_ACCEL_INIT_INSTRUCTION_NUM (6)
#define BMI088_ACCEL_RANGE (BMI088_ACCEL_RANGE_24G)
static const uint8_t BMI088_ACCEL_REGISTER_CONFIG[6][2] = {
    // 开启加速度计电源
    {offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CTRL_RW), 0x04},
    // 将加速度计从默认挂起状态0x03改为工作状态0x00
    {offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CONF_RW), 0x00},
    // 加速度计无滤波器, 频率1600Hz
    {offsetof(Struct_BMI088_Accel_Register, ACC_CONF_RW), (0x0a << 4) | 0x0c},
    // 加速度计量程
    {offsetof(Struct_BMI088_Accel_Register, ACC_RANGE_RW), BMI088_ACCEL_RANGE},
    // 中断1号引脚配置推挽输出模式
    {offsetof(Struct_BMI088_Accel_Register, INT1_IO_CTRL_RW), 0x01 << 3},
    // 配置为如果数据准备好就中断
    {offsetof(Struct_BMI088_Accel_Register, INT_MAP_DATA_RW), 0x01 << 2},
};
#define HEATER_NOMINAL_VOLTAGE (25.2f)
#define HEATER_PREHEAT_POWER (1000.0f)
#define HEATER_PREHEAT_BASE_TEMPERATURE (45.0f)
#define HEATER_TARGET_TEMPERATURE (50.0f)
#define TEMPERATURE_STALE_TIMEOUT_US (500000U)
#define TEMPERATURE_REBASE_SAMPLE_COUNT (3U)

void BMI088_Accel_Default(Struct_BMI088_Accel *self)
{
    memset(self, 0, sizeof(*self));
    self->Valid_Flag = true;
}

static bool BMI088_Accel_Check_Chip_Id(const Struct_BMI088_Accel *self, uint8_t Max_Attempts);
static uint8_t BMI088_Accel_Read_Single_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address);
static uint8_t BMI088_Accel_Read_Multi_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address, uint32_t Rx_Length);
static uint8_t BMI088_Accel_Write_Single_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address, const uint8_t *Tx_Data_Buffer);

uint32_t BMI088_Accel_Get_Temperature_Outlier_Counter(const Struct_BMI088_Accel *self)
{
    return (self->Temperature_Outlier_Counter);
}

uint32_t BMI088_Accel_Get_Accel_Invalid_Counter(const Struct_BMI088_Accel *self)
{
    return (self->Accel_Invalid_Counter);
}

uint32_t BMI088_Accel_Get_Temperature_Stale_Counter(const Struct_BMI088_Accel *self)
{
    return (self->Temperature_Stale_Counter);
}

bool BMI088_Accel_Get_Temperature_Valid_Flag(const Struct_BMI088_Accel *self)
{
    return BMI088_Accel_Get_Temperature_State(self).Data_Valid;
}

uint32_t BMI088_Accel_Get_Temperature_Age_Us(const Struct_BMI088_Accel *self)
{
    return BMI088_Accel_Get_Temperature_State(self).Age_Us;
}

Struct_BMI088_Accel_Temperature_State BMI088_Accel_Get_Temperature_State(const Struct_BMI088_Accel *self)
{
    Struct_BMI088_Accel_Temperature_State state = {.Age_Us = UINT32_MAX};
    const uint32_t primask = SYS_Enter_Critical();
    state.Now_Timestamp_Us = SYS_Timestamp_Get_Current_Timestamp();
    state.Last_Valid_Timestamp_Us = self->Temperature_Last_Valid_Timestamp;
    state.Temperature = self->Now_Temperature;
    state.Stale_Counter = self->Temperature_Stale_Counter;
    state.Heater_PWM_Compare = self->Heater_PWM_Compare;
    const bool raw_valid = self->Temperature_Valid_Flag;
    SYS_Exit_Critical(primask);

    if (raw_valid)
    {
        const uint64_t age_us = state.Now_Timestamp_Us >= state.Last_Valid_Timestamp_Us
                                    ? state.Now_Timestamp_Us - state.Last_Valid_Timestamp_Us
                                    : UINT64_MAX;
        state.Age_Us = age_us <= UINT32_MAX ? (uint32_t) age_us
                                            : UINT32_MAX;
        state.Data_Valid = age_us <= TEMPERATURE_STALE_TIMEOUT_US;
    }
    return state;
}

static bool BMI088_Accel_Check_Chip_Id(const Struct_BMI088_Accel *self, uint8_t Max_Attempts)
{
    const uint8_t chip_id_address = offsetof(Struct_BMI088_Accel_Register, ACC_CHIP_ID_RO);
    for (uint32_t attempt = 0; attempt < Max_Attempts; attempt++)
    {
        if (BMI088_Accel_Read_Single_Register(self, chip_id_address) == HAL_OK && self->Register.ACC_CHIP_ID_RO == 0x1e)
        {
            return true;
        }
    }
    return false;
}

/**
 * @brief 初始化BMI088加速度计
 *
 * @param heater_enable 是否使能加热电阻
 */
bool BMI088_Accel_Init(Struct_BMI088_Accel *self, bool heater_enable)
{
    const uint8_t max_attempts = 5;
    self->Valid_Flag = false;
    self->Temperature_Valid_Flag = false;
    self->Temperature_Stale_Latched = false;
    self->Temperature_Rebase_Count = 0U;
    self->Temperature_Outlier_Counter = 0U;
    self->Temperature_Stale_Counter = 0U;
    self->Accel_Invalid_Counter = 0U;
    // 绑定SPI
    self->SPI_Manage_Object = &SPI2_Manage_Object;

    // 绑定片选
    self->CS_GPIO_Port = BMI088_ACCEL__SPI_CS_GPIO_Port;
    self->CS_Pin = BMI088_ACCEL__SPI_CS_Pin;
    self->Activate_Pin_State = GPIO_PIN_RESET;

    // 绑定加热电阻定时器
    self->htim = &htim3;
    self->TIM_Channel = TIM_CHANNEL_4;

    self->Heater_Enable = heater_enable;

    // 初始化PID
    PID_InitTypeDef config;
    PID_Default_Config(&config);
    config.K_P = 100.0f;
    config.K_I = 10.0f;
    config.I_Out_Max = 300.0f;
    config.Out_Max = 500.0f;
    config.D_T = 0.128f;
    PID_Init(&self->PID_Temperature, &config);

    // 启动PWM
    if (self->Heater_Enable)
    {
        if (HAL_TIM_PWM_Start(self->htim, self->TIM_Channel) != HAL_OK)
        {
            self->Heater_Enable = false;
            return false;
        }
        __HAL_TIM_SET_COMPARE(self->htim, self->TIM_Channel, 0);
    }

    // BMI088 手册 5.3.22 规定软复位后等待 1 ms。
    const uint8_t reset = 0xb6;
    if (!BMI088_Accel_Check_Chip_Id(self, max_attempts) ||
        BMI088_Accel_Write_Single_Register(self, offsetof(Struct_BMI088_Accel_Register, ACC_SOFTRESET_WO), &reset) != HAL_OK)
    {
        return false;
    }
    SYS_Timestamp_Delay_Millisecond(1);
    if (!BMI088_Accel_Check_Chip_Id(self, max_attempts))
    {
        return false;
    }

    const uint8_t *register_bytes = (const uint8_t *) &self->Register;
    for (uint32_t i = 0; i < BMI088_ACCEL_INIT_INSTRUCTION_NUM; i++)
    {
        const uint8_t address = BMI088_ACCEL_REGISTER_CONFIG[i][0];
        const uint8_t value = BMI088_ACCEL_REGISTER_CONFIG[i][1];
        // 挂起及上电切换期间需要 1 ms 同步，进入正常模式后只需 2 us。
        const bool power_config = address == offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CTRL_RW) ||
                                  address == offsetof(Struct_BMI088_Accel_Register, ACC_PWR_CONF_RW);
        const uint32_t write_delay_us = power_config ? 1000U : 2U;
        bool configured = false;
        for (uint8_t attempt = 0; attempt < max_attempts && !configured; attempt++)
        {
            if (BMI088_Accel_Write_Single_Register(self, address, &value) == HAL_OK)
            {
                SYS_Timestamp_Delay_Microsecond(write_delay_us);
                configured = BMI088_Accel_Read_Single_Register(self, address) == HAL_OK &&
                             register_bytes[address] == value;
            }
        }
        if (!configured)
        {
            return false;
        }
    }

    // 预读取一次加速度计数据
    return BMI088_Accel_Read_Multi_Register(self, offsetof(Struct_BMI088_Accel_Register, ACC_X_RO), 6) == HAL_OK;
}

/**
 * @brief SPI接收回调函数, 处理加速度计数据
 *
 */
void BMI088_Accel_SPI_RxCpltCallback(Struct_BMI088_Accel *self)
{
    uint8_t spi_init_address = self->SPI_Manage_Object->Tx_Buffer[0] & ~BMI088_ACCEL_READ_MASK;

    memcpy((uint8_t *) (&self->Register) + spi_init_address, &self->SPI_Manage_Object->Rx_Buffer[1 + BMI088_ACCEL_SPI_RX_RESERVED], self->SPI_Manage_Object->Rx_Buffer_Length);

    // 处理数据
    if (spi_init_address == offsetof(Struct_BMI088_Accel_Register, ACC_X_RO))
    {
        // 读取加速度计数据完成

        self->Vector_Raw_Accel.Data[0] = (float) (self->Register.ACC_X_RO) / 32768.0f * (1 << (BMI088_ACCEL_RANGE + 1)) * 1.5f * GRAVITY_ACCELERATION;
        self->Vector_Raw_Accel.Data[1] = (float) (self->Register.ACC_Y_RO) / 32768.0f * (1 << (BMI088_ACCEL_RANGE + 1)) * 1.5f * GRAVITY_ACCELERATION;
        self->Vector_Raw_Accel.Data[2] = (float) (self->Register.ACC_Z_RO) / 32768.0f * (1 << (BMI088_ACCEL_RANGE + 1)) * 1.5f * GRAVITY_ACCELERATION;

        if (Basic_Math_Is_Invalid_Float(self->Vector_Raw_Accel.Data[0]) || Basic_Math_Is_Invalid_Float(self->Vector_Raw_Accel.Data[1]) || Basic_Math_Is_Invalid_Float(self->Vector_Raw_Accel.Data[2]))
        {
            self->Valid_Flag = false;
            self->Accel_Invalid_Counter++;
        }
        else
        {
            self->Valid_Flag = true;
        }
    }
    else if (spi_init_address == offsetof(Struct_BMI088_Accel_Register, TEMP_MSB_RO))
    {
        // 读取温度计数据完成
        int16_t raw_temperature = (int16_t) (self->Register.TEMP_MSB_RO << 3 | self->Register.TEMP_LSB_RO >> 5);
        if ((raw_temperature & 0x0400) != 0)
        {
            raw_temperature -= 1 << 11;
        }
        const float temperature = 23.0f + (float) raw_temperature * 0.125f;
        const bool physical_outlier = temperature < BMI088_TEMPERATURE_MIN || temperature > BMI088_TEMPERATURE_MAX;
        const bool step_outlier = self->Temperature_Valid_Flag &&
                                  fabsf(temperature - self->Now_Temperature) > BMI088_TEMPERATURE_MAX_STEP;
        if (physical_outlier || step_outlier)
        {
            self->Temperature_Outlier_Counter++;
            self->Temperature_Valid_Flag = false;
            self->Temperature_Rebase_Count = 0U;
        }
        else if (self->Temperature_Valid_Flag)
        {
            self->Now_Temperature = temperature;
            self->Temperature_Last_Valid_Timestamp = SYS_Timestamp_Get_Current_Timestamp();
        }
        else
        {
            if (self->Temperature_Rebase_Count == 0U ||
                fabsf(temperature - self->Temperature_Rebase_Candidate) > BMI088_TEMPERATURE_MAX_STEP)
            {
                self->Temperature_Rebase_Candidate = temperature;
                self->Temperature_Rebase_Count = 1U;
            }
            else
            {
                self->Temperature_Rebase_Candidate = temperature;
                self->Temperature_Rebase_Count++;
            }

            if (self->Temperature_Rebase_Count >= TEMPERATURE_REBASE_SAMPLE_COUNT)
            {
                self->Now_Temperature = self->Temperature_Rebase_Candidate;
                self->Temperature_Last_Valid_Timestamp = SYS_Timestamp_Get_Current_Timestamp();
                self->Temperature_Rebase_Count = 0U;
                __DMB();
                self->Temperature_Valid_Flag = true;
                self->Temperature_Stale_Latched = false;
            }
        }
    }
}

/**
 * @brief SPI请求加速度计数据
 *
 */
uint8_t BMI088_Accel_SPI_Request_Accel(Struct_BMI088_Accel *self)
{
    uint8_t tx_data[2] = {0};
    tx_data[0] = (uint8_t) (offsetof(Struct_BMI088_Accel_Register, ACC_X_RO) | BMI088_ACCEL_READ_MASK);

    return SPI_Transmit_Receive_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                                     self->Activate_Pin_State, tx_data, sizeof(tx_data), 6, false);
}

/**
 * @brief SPI请求温度计数据
 *
 */
uint8_t BMI088_Accel_SPI_Request_Temperature(Struct_BMI088_Accel *self)
{
    uint8_t tx_data[2] = {0};
    tx_data[0] = (uint8_t) (offsetof(Struct_BMI088_Accel_Register, TEMP_MSB_RO) | BMI088_ACCEL_READ_MASK);

    return SPI_Transmit_Receive_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                                     self->Activate_Pin_State, tx_data, sizeof(tx_data), 2, false);
}

/**
 * @brief 由 128 ms 周期任务回调更新加热控制。
 */
void BMI088_Accel_TIM_128ms_Heater_PID_PeriodElapsedCallback(Struct_BMI088_Accel *self)
{
    if (self->Heater_Enable)
    {
        const Struct_BMI088_Accel_Temperature_State temperature_state =
            BMI088_Accel_Get_Temperature_State(self);
        if (!temperature_state.Data_Valid ||
            Basic_Math_Is_Invalid_Float(temperature_state.Temperature))
        {
            if (!self->Temperature_Stale_Latched)
            {
                self->Temperature_Stale_Counter++;
                self->Temperature_Stale_Latched = true;
            }
            self->Heater_PWM_Compare = 0U;
            __HAL_TIM_SET_COMPARE(self->htim, self->TIM_Channel, 0);
            return;
        }
        self->Temperature_Stale_Latched = false;

        const float voltage = Power_Get_Power_Voltage(&BSP_Power);
        if (Basic_Math_Is_Invalid_Float(voltage) || voltage < 10.0f)
        {
            self->Heater_PWM_Compare = 0;
            __HAL_TIM_SET_COMPARE(self->htim, self->TIM_Channel, 0);
            PID_Set_Integral_Error(&self->PID_Temperature, 0);
            return;
        }

        // 是否开启预热
        if (temperature_state.Temperature < HEATER_PREHEAT_BASE_TEMPERATURE)
        {
            // 需要预热
            self->Heater_Preheat_Finished_Flag = false;
        }
        else
        {
            // 不需要预热
            self->Heater_Preheat_Finished_Flag = true;
        }

        float tmp;
        if (!self->Heater_Preheat_Finished_Flag)
        {
            tmp = HEATER_PREHEAT_POWER;
        }
        else
        {
            PID_Set_Now(&self->PID_Temperature, temperature_state.Temperature);
            PID_Set_Target(&self->PID_Temperature, HEATER_TARGET_TEMPERATURE);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Temperature);
            tmp = PID_Get_Out(&self->PID_Temperature);
        }
        float output = tmp / (voltage * voltage) * HEATER_NOMINAL_VOLTAGE * HEATER_NOMINAL_VOLTAGE;
        output = Basic_Math_Is_Invalid_Float(output) ? 0.0f : Basic_Math_Constrain_f32(output, 0.0f, 10000.0f);
        self->Heater_PWM_Compare = (uint32_t) output;
        __HAL_TIM_SET_COMPARE(self->htim, self->TIM_Channel, self->Heater_PWM_Compare);
    }
    else
    {
        self->Heater_PWM_Compare = 0U;
        __HAL_TIM_SET_COMPARE(self->htim, self->TIM_Channel, 0);
    }
}

/**
 * @brief 阻塞读取单个寄存器，由 SPI 接收回调填充寄存器缓存
 *
 * @param Register_Address 寄存器地址
 */
static uint8_t BMI088_Accel_Read_Single_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address)
{
    uint8_t tx_data[2] = {0};
    tx_data[0] = (uint8_t) (Register_Address | BMI088_ACCEL_READ_MASK);

    return SPI_Transmit_Receive_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                                     self->Activate_Pin_State, tx_data, sizeof(tx_data), 1, true);
}

/** * @brief 阻塞读取多个寄存器，由 SPI 接收回调填充寄存器缓存
 *
 * @param Register_Address 寄存器地址
 * @param Rx_Length 接收数据长度
 */
static uint8_t BMI088_Accel_Read_Multi_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address, uint32_t Rx_Length)
{
    const uint32_t tx_length = 2U;
    if (Rx_Length > (SPI_BUFFER_SIZE - tx_length))
    {
        return HAL_ERROR;
    }
    uint8_t tx_data[2] = {0};
    tx_data[0] = (uint8_t) (Register_Address | BMI088_ACCEL_READ_MASK);

    return SPI_Transmit_Receive_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                                     self->Activate_Pin_State, tx_data, sizeof(tx_data), (uint16_t) Rx_Length, true);
}

/**
 * @brief 写入单个寄存器
 *
 * @param Register_Address 寄存器地址
 * @param Tx_Data_Buffer 发送数据缓冲区
 */
static uint8_t BMI088_Accel_Write_Single_Register(const Struct_BMI088_Accel *self, uint8_t Register_Address, const uint8_t *Tx_Data_Buffer)
{
    const uint8_t tx_data[2] = {Register_Address, Tx_Data_Buffer[0]};

    return SPI_Transmit_Data(self->SPI_Manage_Object->SPI_Handler, self->CS_GPIO_Port, self->CS_Pin,
                             self->Activate_Pin_State, tx_data, sizeof(tx_data), true);
}
