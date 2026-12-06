/**
 * @file bsp_bmi088.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088 双传感器采集调度、SPI 恢复与 VQF 姿态解算。
 * @version 0.1
 * @date 2025-08-26 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_bmi088.h"

extern osThreadId_t BMI088TaskHandle;

/* Private variables ---------------------------------------------------------*/

Struct_BMI088 BSP_BMI088;

static float Matrix_Determinant_3x3(const Struct_Mat3_f32 *matrix)
{
    const float *a = matrix->Data;
    return a[0] * (a[4] * a[8] - a[5] * a[7]) -
           a[1] * (a[3] * a[8] - a[5] * a[6]) +
           a[2] * (a[3] * a[7] - a[4] * a[6]);
}
static bool all_finite(const float *values, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (!isfinite(values[i]))
            return false;
    return true;
}
void BMI088_VQF_Config_Default(Struct_BMI088_VQF_Config *config)
{
    VQF_Parameter_Default(&config->Parameter);
    config->Gyro_D_T = 0.0005f;
    config->Accel_D_T = 0.004f;
}
void BMI088_Calibration_Default(Struct_BMI088_Calibration *calibration)
{
    *calibration = (Struct_BMI088_Calibration){.Accel_Affine = {1.0f, 0, 0, 0, 1.0f, 0, 0, 0, 1.0f}};
}

#define TRANSFERING_TIMEOUT (1000U)
#define RECOVERY_RETRY_INTERVAL_US (10000U)
#define D_T_TIMEOUT_THRESHOLD (0.1f)
#define PUBLICATION_INTERVAL_US (5000)

static void BMI088_Update_Sensor_Transform_Cache(Struct_BMI088 *self);
static void BMI088_Recover_SPI(Struct_BMI088 *self, uint8_t reason);
static void BMI088_Mark_Ready(Struct_BMI088 *self, Enum_BMI088_Sensor sensor, uint64_t timestamp, bool replace);
static void BMI088_Set_Accel_Update_Result(Struct_BMI088 *self, bool accepted, uint8_t reject_reason);

/**
 * @brief 设置BMI088内部VQF的初始化参数
 *
 * @param config VQF配置
 * @note 只接受初始化前的配置，避免运行中修改采样周期或滤波参数破坏内部状态。
 */
void BMI088_Set_VQF_Config(Struct_BMI088 *self, const Struct_BMI088_VQF_Config *config)
{
    if (config == NULL)
        return;
    const float accel_interval_us = config->Accel_D_T * 1000000.0f;
    if (self->Init_Finished_Flag || !isfinite(config->Gyro_D_T) || config->Gyro_D_T <= 0.0f ||
        !(accel_interval_us >= 1.0f && accel_interval_us < 0x1p64f))
    {
        return;
    }
    self->VQF_Config = *config;
    self->VQF_Configured = true;
    self->Accel_Interval_Us = (uint64_t) accel_interval_us;
}

bool BMI088_Set_Calibration(Struct_BMI088 *self, const Struct_BMI088_Calibration *calibration)
{
    if (self->Init_Finished_Flag)
    {
        return false;
    }

    if (!calibration)
        return false;
    Struct_Mat3_f32 affine;
    memcpy(affine.Data, calibration->Accel_Affine, sizeof(affine.Data));
    if (!all_finite(affine.Data, 9) || !all_finite(calibration->Accel_Bias_G, 3) ||
        !all_finite(calibration->Gyro_Zero_Offset, 3))
        return false;
    const float det = Matrix_Determinant_3x3(&affine);
    if (!isfinite(det) || det <= 1.0e-6f)
        return false;
    self->Calibration = *calibration;
    self->Calibration_Configured = true;
    BMI088_Update_Sensor_Transform_Cache(self);
    return true;
}

bool BMI088_Set_Mount_Rotation(Struct_BMI088 *self, const Struct_Mat3_f32 *rotation_matrix)
{
    if (self->Init_Finished_Flag || !rotation_matrix || !all_finite(rotation_matrix->Data, 9))
    {
        return false;
    }

    const float det = Matrix_Determinant_3x3(rotation_matrix);
    if (!isfinite(det) || fabsf(det - 1.0f) > 1.0e-3f)
    {
        return false;
    }

    for (uint32_t row = 0; row < 3; row++)
    {
        for (uint32_t col = 0; col < 3; col++)
        {
            const float expected = row == col ? 1.0f : 0.0f;
            float dot = 0.0f;
            for (uint32_t k = 0; k < 3; ++k)
                dot += rotation_matrix->Data[3 * k + row] * rotation_matrix->Data[3 * k + col];
            if (fabsf(dot - expected) > 1.0e-3f)
            {
                return false;
            }
        }
    }

    self->Matrix_Mount_Rotation = *rotation_matrix;
    self->Mount_Configured = true;
    BMI088_Update_Sensor_Transform_Cache(self);
    return true;
}

static void BMI088_Update_Sensor_Transform_Cache(Struct_BMI088 *self)
{
    const Struct_BMI088_Calibration cal = BMI088_Get_Calibration(self);
    const Struct_Mat3_f32 mount = BMI088_Get_Mount_Rotation(self);
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t col = 0; col < 3; ++col)
        {
            float sum = 0.0f;
            for (size_t k = 0; k < 3; ++k)
                sum += mount.Data[3 * row + k] * cal.Accel_Affine[3 * k + col];
            self->Matrix_Accel_Transform.Data[3 * row + col] = sum;
        }
    }
    Struct_Vec3_f32 bias;
    memcpy(bias.Data, cal.Accel_Bias_G, sizeof(bias.Data));
    self->Vector_Accel_Bias_Body_G = Mat3_Mul_Vector(mount, bias);
    memcpy(self->Vector_Gyro_Zero_Offset.Data, cal.Gyro_Zero_Offset, sizeof(self->Vector_Gyro_Zero_Offset.Data));
}

static void BMI088_Load_Defaults(Struct_BMI088 *self)
{
    if (!self->Calibration_Configured)
        BMI088_Calibration_Default(&self->Calibration);
    if (!self->Mount_Configured)
        self->Matrix_Mount_Rotation = Mat3_Identity();
    if (!self->VQF_Configured)
    {
        BMI088_VQF_Config_Default(&self->VQF_Config);
        self->Accel_Interval_Us = 4000U;
    }
    if (!self->Defaults_Loaded)
    {
        self->D_T = 0.0005f;
        self->Quarternion = Quaternion_Identity();
        self->Defaults_Loaded = true;
    }
}

void BMI088_Default(Struct_BMI088 *self)
{
    memset(self, 0, sizeof(*self));
    BMI088_Load_Defaults(self);
    self->Matrix_Accel_Transform = Mat3_Identity();
    BMI088_Accel_Default(&self->BMI088_Accel);
    BMI088_Gyro_Default(&self->BMI088_Gyro);
}

/**
 * @brief 初始化BMI088
 *
 */
bool BMI088_Init(Struct_BMI088 *self)
{
    BMI088_Load_Defaults(self);
    BMI088_Update_Sensor_Transform_Cache(self);
    self->Init_Finished_Flag = false;
    self->SPI_Manage_Object = &SPI2_Manage_Object;

    const bool accel_ready = BMI088_Accel_Init(&self->BMI088_Accel, true);
    const bool gyro_ready = BMI088_Gyro_Init(&self->BMI088_Gyro);
    if (!accel_ready || !gyro_ready)
    {
        return false;
    }
    Filter_VQF_Init(&self->Filter_VQF, &self->VQF_Config.Parameter,
                    self->VQF_Config.Gyro_D_T,
                    self->VQF_Config.Accel_D_T);

    self->Init_Finished_Flag = true;
    return true;
}

void BMI088_SPI_RxCpltCallback(Struct_BMI088 *self)
{
    const bool accel_chip = self->SPI_Manage_Object->Activate_GPIOx == BMI088_ACCEL__SPI_CS_GPIO_Port &&
                            self->SPI_Manage_Object->Activate_GPIO_Pin == BMI088_ACCEL__SPI_CS_Pin;
    if (!self->Init_Finished_Flag)
    {
        if (accel_chip)
        {
            BMI088_Accel_SPI_RxCpltCallback(&self->BMI088_Accel);
        }
        else
        {
            BMI088_Gyro_SPI_RxCallback(&self->BMI088_Gyro, 0U);
        }
        return;
    }

    // EXTI、SPI2 和 SPI2 DMA 同优先级，回调处理期间不会互相抢占。
    const Enum_BMI088_Sensor sensor = self->Active_Sensor;
    const bool valid_transfer = self->SPI_State == BMI088_SPI_STATE_STARTING ||
                                self->SPI_State == BMI088_SPI_STATE_IN_FLIGHT;
    const bool valid_frame = sensor == BMI088_SENSOR_GYRO
                                 ? !accel_chip
                                 : accel_chip && self->SPI_Manage_Object->Rx_Buffer_Length ==
                                                     (sensor == BMI088_SENSOR_ACCEL ? 6U : 2U);
    if (!valid_transfer || !valid_frame)
    {
        self->SPI_Manage_Object->Callback_Anomaly_Count++;
        return;
    }

    uint32_t flags = 0U;
    if (sensor == BMI088_SENSOR_GYRO)
    {
        const uint8_t result = BMI088_Gyro_SPI_RxCallback(&self->BMI088_Gyro, self->Active_Ready_Timestamp);
        if ((result & BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED) != 0U)
        {
            BMI088_Mark_Ready(self, BMI088_SENSOR_GYRO, SYS_Timestamp_Get_Now_Microsecond(), false);
            flags |= 0x0002;
        }
        if ((result & BMI088_GYRO_SPI_RESULT_SAMPLES_QUEUED) != 0U)
        {
            flags |= 0x0001;
        }
    }
    else
    {
        BMI088_Accel_SPI_RxCpltCallback(&self->BMI088_Accel);
        if (sensor == BMI088_SENSOR_ACCEL)
        {
            self->Accel_Update_Timestamp = SYS_Timestamp_Get_Now_Microsecond();
            self->Accel_Update_Ready_Timestamp = self->Active_Ready_Timestamp;
        }
    }

    // DMA 完成中断可能早于启动函数返回，保留完成状态供启动方收尾。
    self->SPI_State = self->SPI_State == BMI088_SPI_STATE_STARTING ? BMI088_SPI_STATE_COMPLETED_DURING_START
                                                                   : BMI088_SPI_STATE_IDLE;
    if (flags != 0U)
    {
        osThreadFlagsSet(BMI088TaskHandle, flags);
    }
}

/**
 * @brief EXTI中断回调函数
 *
 * @param GPIO_Pin 中断引脚
 */
void BMI088_EXTI_Flag_Callback(Struct_BMI088 *self, uint16_t GPIO_Pin)
{
    if (!self->Init_Finished_Flag)
        return;

    uint64_t now_timestamp = SYS_Timestamp_Get_Now_Microsecond();

    // 记录当前传感器数据就绪
    if (GPIO_Pin == BMI088_ACCEL__INTERRUPT_Pin)
    {
        BMI088_Mark_Ready(self, BMI088_SENSOR_ACCEL, now_timestamp, true);
    }
    else if (GPIO_Pin == BMI088_GYRO__INTERRUPT_Pin)
    {
        BMI088_Gyro_Notify_FIFO_Interrupt(&self->BMI088_Gyro, now_timestamp);
        BMI088_Mark_Ready(self, BMI088_SENSOR_GYRO, now_timestamp, true);
    }

    BMI088_Service_Transfer(self, false);
}

/**
 * @brief 每 128 ms 请求一次温度读取并更新加热控制。
 */
void BMI088_Calculate_128ms(Struct_BMI088 *self)
{
    if (!self->Init_Finished_Flag)
    {
        return;
    }
    uint64_t now_timestamp = SYS_Timestamp_Get_Now_Microsecond();

    BMI088_Mark_Ready(self, BMI088_SENSOR_TEMPERATURE, now_timestamp, true);
    BMI088_Service_Transfer(self, true);
    BMI088_Accel_TIM_128ms_Heater_PID_PeriodElapsedCallback(&self->BMI088_Accel);
}

void BMI088_Service_1ms(Struct_BMI088 *self)
{
    if (!self->Init_Finished_Flag)
    {
        return;
    }
    const uint64_t now_timestamp = SYS_Timestamp_Get_Now_Microsecond();
    // 一段时间未收到数据就绪中断时轮询 FIFO。已有读请求时保留其时间戳。
    if ((now_timestamp - BMI088_Gyro_Get_FIFO_Last_Interrupt_Timestamp_Us(&self->BMI088_Gyro)) >= 2000U &&
        (now_timestamp - self->Gyro_FIFO_Last_Fallback_Poll_Timestamp) >= 1000U)
    {
        self->Gyro_FIFO_Last_Fallback_Poll_Timestamp = now_timestamp;
        BMI088_Mark_Ready(self, BMI088_SENSOR_GYRO, now_timestamp, false);
    }
    BMI088_Service_Transfer(self, true);
}

static void BMI088_Recover_SPI(Struct_BMI088 *self, uint8_t reason)
{
    self->SPI_Recovery_Counter++;
    // 重试沿用首次触发原因，避免同一帧超时被重复计数。
    if (reason != BMI088_SPI_RECOVERY_NONE)
    {
        self->SPI_Recovery_Last_Reason = reason;
    }
    if ((reason & (BMI088_SPI_RECOVERY_ACCEL_TIMEOUT |
                   BMI088_SPI_RECOVERY_GYRO_TIMEOUT |
                   BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT)) != 0U)
    {
        self->SPI_Transfer_Timeout_Counter++;
    }
    if ((reason & BMI088_SPI_RECOVERY_ACCEL_TIMEOUT) != 0U)
    {
        self->SPI_Accel_Timeout_Counter++;
    }
    if ((reason & BMI088_SPI_RECOVERY_GYRO_TIMEOUT) != 0U)
    {
        self->SPI_Gyro_Timeout_Counter++;
    }
    if ((reason & BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT) != 0U)
    {
        self->SPI_Temperature_Timeout_Counter++;
    }
    const bool recovered = SPI_Recover(self->SPI_Manage_Object->SPI_Handler);
    const uint32_t primask = SYS_Enter_Critical();
    BMI088_Gyro_Reset_Transfer_State(&self->BMI088_Gyro);
    if (recovered)
    {
        self->SPI_State = BMI088_SPI_STATE_IDLE;
    }
    else
    {
        self->SPI_State_Since_Low32 = (uint32_t) SYS_Timestamp_Get_Now_Microsecond();
        self->SPI_State = BMI088_SPI_STATE_RECOVERY_PENDING;
    }
    SYS_Exit_Critical(primask);
}

void BMI088_Service_Transfer(Struct_BMI088 *self, bool Allow_Recovery)
{
    if (!self->Init_Finished_Flag)
    {
        return;
    }

    static const uint8_t timeout_reasons[BMI088_SENSOR_COUNT] = {
        BMI088_SPI_RECOVERY_ACCEL_TIMEOUT, BMI088_SPI_RECOVERY_GYRO_TIMEOUT,
        BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT};
    static const uint8_t start_failure_reasons[BMI088_SENSOR_COUNT] = {
        BMI088_SPI_RECOVERY_ACCEL_START_FAILURE, BMI088_SPI_RECOVERY_GYRO_START_FAILURE,
        BMI088_SPI_RECOVERY_TEMPERATURE_START_FAILURE};

    uint32_t primask = SYS_Enter_Critical();
    if (self->SPI_State == BMI088_SPI_STATE_STARTING ||
        self->SPI_State == BMI088_SPI_STATE_COMPLETED_DURING_START ||
        self->SPI_State == BMI088_SPI_STATE_RECOVERING)
    {
        SYS_Exit_Critical(primask);
        return;
    }

    uint8_t recovery = self->SPI_Recovery_Pending_Reason;
    if (Allow_Recovery)
    {
        SPI_HandleTypeDef *spi_handler = self->SPI_Manage_Object->SPI_Handler;
        if (self->SPI_State == BMI088_SPI_STATE_IN_FLIGHT)
        {
            const uint32_t now = (uint32_t) SYS_Timestamp_Get_Now_Microsecond();
            const uint32_t elapsed = now - self->SPI_State_Since_Low32;
            if (elapsed >= TRANSFERING_TIMEOUT)
            {
                SPI_Capture_Timeout_Snapshot(spi_handler, elapsed);
                recovery |= timeout_reasons[self->Active_Sensor];
            }
        }
        const bool retry = self->SPI_State == BMI088_SPI_STATE_RECOVERY_PENDING;
        if (retry)
        {
            const uint32_t now = (uint32_t) SYS_Timestamp_Get_Now_Microsecond();
            if (now - self->SPI_State_Since_Low32 < RECOVERY_RETRY_INTERVAL_US)
            {
                SYS_Exit_Critical(primask);
                return;
            }
        }
        if (SPI_Has_Error(spi_handler))
        {
            recovery |= BMI088_SPI_RECOVERY_HAL_ERROR;
        }
        if (retry || recovery != BMI088_SPI_RECOVERY_NONE)
        {
            if (self->SPI_State == BMI088_SPI_STATE_IN_FLIGHT)
            {
                // 将中止的请求放回待处理槽，新到达的请求时间优先保留。
                uint64_t *ready = &self->Ready_Timestamps[self->Active_Sensor];
                if (*ready == 0U)
                {
                    *ready = self->Active_Ready_Timestamp;
                }
            }
            self->SPI_Recovery_Pending_Reason = BMI088_SPI_RECOVERY_NONE;
            self->SPI_State = BMI088_SPI_STATE_RECOVERING;
            SYS_Exit_Critical(primask);

            BMI088_Recover_SPI(self, retry ? (uint8_t) BMI088_SPI_RECOVERY_NONE : recovery);
            return;
        }
    }

    if (self->SPI_State != BMI088_SPI_STATE_IDLE || recovery != BMI088_SPI_RECOVERY_NONE)
    {
        SYS_Exit_Critical(primask);
        return;
    }

    // 共用 SPI2 的三类请求轮流获得总线，避免高频陀螺仪挤占加速度和温度读取。
    uint8_t index = self->Next_Sensor;
    for (uint8_t scanned = 0; scanned < BMI088_SENSOR_COUNT; scanned++, index = (index + 1) % BMI088_SENSOR_COUNT)
    {
        if (self->Ready_Timestamps[index] == 0U)
        {
            continue;
        }

        const Enum_BMI088_Sensor sensor = (Enum_BMI088_Sensor) index;
        self->Active_Sensor = sensor;
        self->Active_Ready_Timestamp = self->Ready_Timestamps[index];
        self->Ready_Timestamps[index] = 0U;
        self->SPI_State = BMI088_SPI_STATE_STARTING;
        SYS_Exit_Critical(primask);

        uint8_t status;
        switch (sensor)
        {
        case BMI088_SENSOR_ACCEL:
            status = BMI088_Accel_SPI_Request_Accel(&self->BMI088_Accel);
            break;
        case BMI088_SENSOR_GYRO:
            status = BMI088_Gyro_SPI_Request_Gyro(&self->BMI088_Gyro);
            break;
        default:
            status = BMI088_Accel_SPI_Request_Temperature(&self->BMI088_Accel);
            break;
        }

        primask = SYS_Enter_Critical();
        if (status == HAL_OK)
        {
            self->Next_Sensor = (index + 1) % BMI088_SENSOR_COUNT;
            if (self->SPI_State == BMI088_SPI_STATE_COMPLETED_DURING_START)
            {
                self->SPI_State = BMI088_SPI_STATE_IDLE;
            }
            else
            {
                self->SPI_State_Since_Low32 = (uint32_t) SYS_Timestamp_Get_Now_Microsecond();
                self->SPI_State = BMI088_SPI_STATE_IN_FLIGHT;
            }
        }
        else
        {
            if (self->Ready_Timestamps[index] == 0U)
            {
                self->Ready_Timestamps[index] = self->Active_Ready_Timestamp;
            }
            const uint8_t reason = start_failure_reasons[index];
            self->SPI_State = Allow_Recovery ? BMI088_SPI_STATE_RECOVERING : BMI088_SPI_STATE_IDLE;
            if (Allow_Recovery)
            {
                SYS_Exit_Critical(primask);
                BMI088_Recover_SPI(self, reason);
                return;
            }
            else
            {
                self->SPI_Recovery_Pending_Reason = reason;
            }
        }
        SYS_Exit_Critical(primask);
        return;
    }
    SYS_Exit_Critical(primask);
}

/**
 * @brief 使用VQF处理一帧BMI088数据
 */
void BMI088_Calculate(Struct_BMI088 *self)
{
    if (!self->Init_Finished_Flag)
    {
        return;
    }
    const uint64_t calculate_start_timestamp = SYS_Timestamp_Get_Now_Microsecond();
    Struct_BMI088_Gyro_Sample gyro_sample = {0};
    if (!BMI088_Gyro_Pop_Sample(&self->BMI088_Gyro, &gyro_sample))
    {
        return;
    }

    if (!self->Accel_Observation_Pending)
    {
        // 一次复制样本、有效标志及时间戳，避免混用两次 DMA 完成的数据。
        const uint32_t primask = SYS_Enter_Critical();
        const uint64_t accel_update = self->Accel_Update_Timestamp;
        const uint64_t accel_timestamp = self->Accel_Update_Ready_Timestamp;
        const Struct_Vec3_f32 accel_snapshot = BMI088_Accel_Get_Raw_Accel(&self->BMI088_Accel);
        const bool accel_valid_snapshot = BMI088_Accel_Get_Valid_Flag(&self->BMI088_Accel);
        SYS_Exit_Critical(primask);

        if (accel_update != 0U)
        {
            if (self->Pending_Accel_Timestamp == 0U ||
                accel_timestamp / self->Accel_Interval_Us !=
                    self->Pending_Accel_Timestamp / self->Accel_Interval_Us)
            {
                self->Vector_Pending_Accel = accel_snapshot;
                self->Pending_Accel_Timestamp = accel_timestamp;
                self->Pending_Accel_Valid = accel_valid_snapshot;
                self->Accel_Observation_Pending = true;
            }
            const uint32_t clear_primask = SYS_Enter_Critical();
            // 只清除已复制的更新，保留复制后中断登记的新样本。
            if (self->Accel_Update_Timestamp == accel_update && self->Accel_Update_Ready_Timestamp == accel_timestamp)
            {
                self->Accel_Update_Timestamp = 0U;
            }
            SYS_Exit_Critical(clear_primask);
        }
    }

    const Struct_Vec3_f32 raw_accel =
        self->Accel_Observation_Pending ? self->Vector_Pending_Accel
                                        : BMI088_Accel_Get_Raw_Accel(&self->BMI088_Accel);
    self->Vector_Original_Accel = Mat3_Mul_Vector(self->Matrix_Accel_Transform, raw_accel);
    const bool gyro_valid = gyro_sample.Valid != 0;
    Struct_Vec3_f32 corrected_gyro;
    for (size_t i = 0; i < 3; ++i)
    {
        self->Vector_Original_Accel.Data[i] += self->Vector_Accel_Bias_Body_G.Data[i] * GRAVITY_ACCELERATION;
        self->Vector_Original_Gyro.Data[i] = gyro_sample.Gyro_Rad_S[i];
        corrected_gyro.Data[i] = gyro_valid ? self->Vector_Original_Gyro.Data[i] + self->Vector_Gyro_Zero_Offset.Data[i]
                                            : self->Vector_Original_Gyro.Data[i];
    }
    self->Vector_Fixed_Corrected_Gyro = Mat3_Mul_Vector(self->Matrix_Mount_Rotation, corrected_gyro);
    self->Accel_Norm = Vec3_Norm(self->Vector_Original_Accel);

    // 样本时间用于检测乱序和长间隙，VQF 按配置的名义周期积分。
    if (self->VQF_Pre_Timestamp == 0U)
    {
        self->D_T = self->VQF_Config.Gyro_D_T;
        self->VQF_Pre_Timestamp = gyro_sample.Timestamp_Us;
    }
    else if (gyro_sample.Timestamp_Us <= self->VQF_Pre_Timestamp)
    {
        self->Timestamp_Anomaly_Counter++;
        return;
    }
    else
    {
        self->D_T = (float) (gyro_sample.Timestamp_Us - self->VQF_Pre_Timestamp) /
                    1000000.0f;
        self->VQF_Pre_Timestamp = gyro_sample.Timestamp_Us;
        if (self->D_T > D_T_TIMEOUT_THRESHOLD)
        {
            self->Sensor_Ready_Gap_Counter++;
            Filter_VQF_Reset(&self->Filter_VQF);
            self->VQF_Reset_Counter++;
            self->D_T = self->VQF_Config.Gyro_D_T;
        }
    }

    if (gyro_valid)
    {
        Filter_VQF_Update_Gyro(&self->Filter_VQF, self->Vector_Fixed_Corrected_Gyro);
    }

    // FIFO 可能仍在处理历史陀螺仪样本，等其采样时间追上再融合加速度观测。
    if (self->Accel_Observation_Pending &&
        self->Pending_Accel_Timestamp <= gyro_sample.Timestamp_Us)
    {
        if (self->Pending_Accel_Valid &&
            !Basic_Math_Is_Invalid_Float(self->Accel_Norm) &&
            self->Accel_Norm > 1.0e-6f)
        {
            Filter_VQF_Update_Accel(&self->Filter_VQF, self->Vector_Original_Accel);
            BMI088_Set_Accel_Update_Result(self, true, BMI088_ACCEL_REJECT_NONE);
        }
        else
        {
            BMI088_Set_Accel_Update_Result(self, false, BMI088_ACCEL_REJECT_INVALID);
        }
        self->Accel_Observation_Pending = false;
    }

    const Struct_Quaternion_f32 quaternion = Filter_VQF_Get_Quaternion_6D(&self->Filter_VQF);
    const Struct_Vec3_f32 euler_angle = Quaternion_To_Euler(quaternion);
    const Struct_Mat3_f32 rotation_matrix = Quaternion_To_Rotation_Matrix(quaternion);
    const Struct_Vec4_f32 axis_angle = Quaternion_To_Axis_Angle(quaternion);

    // 先将世界系重力转回机体系，抵消加速度计的重力分量，再旋转到世界系。
    Struct_Vec3_f32 accel_body = self->Vector_Original_Accel;
    for (size_t i = 0; i < 3; ++i)
        accel_body.Data[i] -= rotation_matrix.Data[6 + i] * GRAVITY_ACCELERATION;
    const Struct_Vec3_f32 accel_world = Mat3_Mul_Vector(rotation_matrix, accel_body);
    const Struct_Vec3_f32 gyro_body = Filter_VQF_Get_Last_Corrected_Gyro(&self->Filter_VQF);
    const Struct_Vec3_f32 gyro_world = Mat3_Mul_Vector(rotation_matrix, gyro_body);
    const uint64_t calc_time_us = SYS_Timestamp_Get_Now_Microsecond() - calculate_start_timestamp;

    const uint32_t primask = SYS_Enter_Critical();
    self->Quarternion = quaternion;
    self->Vector_Euler_Angle = euler_angle;
    self->Matrix_Rotation = rotation_matrix;
    self->Vector_Axis_Angle = axis_angle;
    self->Vector_Accel_Body = accel_body;
    self->Vector_Accel = accel_world;
    self->Vector_Gyro_Body = gyro_body;
    self->Vector_Gyro = gyro_world;
    self->Calculating_Time = calc_time_us;
    SYS_Exit_Critical(primask);
}

void BMI088_Publish_Health_And_Telemetry(Struct_BMI088 *self)
{
    const uint64_t now_us = SYS_Timestamp_Get_Now_Microsecond();
    if (now_us - self->Health_Snapshot.Published_At_Us < PUBLICATION_INTERVAL_US)
    {
        return;
    }

    const uint32_t primask = SYS_Enter_Critical();
    self->Health_Snapshot.Published_At_Us = now_us;
    self->Health_Snapshot.SPI2_Error_Counter = SPI_Get_Error_Count(self->SPI_Manage_Object->SPI_Handler);
    self->Health_Snapshot.SPI_Transfer_Timeout_Counter = self->SPI_Transfer_Timeout_Counter;
    self->Health_Snapshot.SPI_Recovery_Counter = self->SPI_Recovery_Counter;
    self->Health_Snapshot.Gyro_Queue_Drop_Count = BMI088_Gyro_Get_Queue_Drop_Count(&self->BMI088_Gyro);
    self->Health_Snapshot.Gyro_FIFO_Overrun_Count = BMI088_Gyro_Get_FIFO_Overrun_Count(&self->BMI088_Gyro);
    self->Health_Snapshot.Gyro_Outlier_Counter = BMI088_Gyro_Get_Outlier_Counter(&self->BMI088_Gyro);
    self->Health_Snapshot.Accel_Update_Rejected_Counter = self->Accel_Update_Rejected_Counter;
    self->Health_Snapshot.Timestamp_Anomaly_Counter = self->Timestamp_Anomaly_Counter;
    self->Health_Snapshot.VQF_Reset_Counter = self->VQF_Reset_Counter;
    self->Health_Snapshot_Valid = true;

    self->Euler_Telemetry.Yaw_rad = self->Vector_Euler_Angle.Data[0];
    self->Euler_Telemetry.Pitch_rad = self->Vector_Euler_Angle.Data[1];
    self->Euler_Telemetry.Roll_rad = self->Vector_Euler_Angle.Data[2];
    SYS_Exit_Critical(primask);
}

bool BMI088_Get_Health_Snapshot(const Struct_BMI088 *self, Struct_BMI088_Health_Snapshot *snapshot, uint64_t *sample_us)
{
    const uint32_t primask = SYS_Enter_Critical();
    *snapshot = self->Health_Snapshot;
    *sample_us = self->VQF_Pre_Timestamp;
    const bool received = self->Health_Snapshot_Valid && *sample_us != 0;
    SYS_Exit_Critical(primask);
    return received;
}

static void BMI088_Mark_Ready(Struct_BMI088 *self, Enum_BMI088_Sensor sensor, uint64_t timestamp, bool replace)
{
    const uint32_t primask = SYS_Enter_Critical();
    uint64_t *ready = &self->Ready_Timestamps[sensor];
    if (replace || *ready == 0U)
    {
        *ready = timestamp;
    }
    SYS_Exit_Critical(primask);
}

static void BMI088_Set_Accel_Update_Result(Struct_BMI088 *self, bool accepted, uint8_t reject_reason)
{
    self->Accel_Update_Result = (accepted ? 1U : 0U) | ((uint32_t) reject_reason << 8U);
    self->Accel_Update_Attempt_Counter++;
    if (!accepted)
    {
        self->Accel_Update_Rejected_Counter++;
    }
}

void BMI088_TIM_128ms_Calculate_PeriodElapsedCallback(void)
{
    BMI088_Calculate_128ms(&BSP_BMI088);
}

void BMI088_TIM_1ms_Service_PeriodElapsedCallback(void)
{
    BMI088_Service_1ms(&BSP_BMI088);
}
