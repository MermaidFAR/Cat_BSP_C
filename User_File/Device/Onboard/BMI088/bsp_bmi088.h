/**
 * @file bsp_bmi088.h
 * @author zzm
 * @brief BMI088设备驱动与VQF姿态解算
 */

#ifndef BSP_BMI088_H
#define BSP_BMI088_H

/* Includes ------------------------------------------------------------------*/

#include "Accel/bsp_bmi088_accel.h"
#include "Gyro/bsp_bmi088_gyro.h"
#include "alg_filter_vqf.h"
#include "alg_quaternion.h"
#include "sys_critical.h"

#include "cmsis_os2.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Exported macros -----------------------------------------------------------*/

    /* Exported types ------------------------------------------------------------*/

    typedef enum Enum_BMI088_Accel_Reject_Reason
    {
        BMI088_ACCEL_REJECT_NONE = 0U,
        BMI088_ACCEL_REJECT_INVALID = 1U << 0,
    } Enum_BMI088_Accel_Reject_Reason;

    typedef enum Enum_BMI088_SPI_Recovery_Reason
    {
        BMI088_SPI_RECOVERY_NONE = 0U,
        BMI088_SPI_RECOVERY_ACCEL_TIMEOUT = 1U << 0,
        BMI088_SPI_RECOVERY_GYRO_TIMEOUT = 1U << 1,
        BMI088_SPI_RECOVERY_TEMPERATURE_TIMEOUT = 1U << 2,
        BMI088_SPI_RECOVERY_HAL_ERROR = 1U << 3,
        BMI088_SPI_RECOVERY_ACCEL_START_FAILURE = 1U << 4,
        BMI088_SPI_RECOVERY_GYRO_START_FAILURE = 1U << 5,
        BMI088_SPI_RECOVERY_TEMPERATURE_START_FAILURE = 1U << 6,
    } Enum_BMI088_SPI_Recovery_Reason;

    typedef struct Struct_BMI088_VQF_Config
    {
        ///< VQF姿态修正、零偏估计和静止检测参数。
        Struct_VQF_Parameter Parameter;
        ///< 陀螺仪名义更新周期，单位 s；2 kHz 采样对应 0.0005 s。
        float Gyro_D_T;
        ///< 加速度计名义更新周期，单位 s；硬件 1600 Hz ODR 经任务抽取至 250 Hz，对应 0.004 s。
        float Accel_D_T;
    } Struct_BMI088_VQF_Config;

    typedef struct Struct_BMI088_Calibration
    {
        ///< 加速度计 3x3 校正矩阵（行优先，无量纲）；默认单位阵。
        float Accel_Affine[9];
        ///< 加速度计零偏，单位 g，按 (Affine * a / g + Bias) * g 叠加；默认全 0。
        float Accel_Bias_G[3];
        ///< 陀螺仪固定零偏补偿，单位 rad/s，按 gyro + offset 叠加；默认全 0。
        float Gyro_Zero_Offset[3];
    } Struct_BMI088_Calibration;

    typedef struct Struct_BMI088_Health_Snapshot
    {
        uint64_t Published_At_Us;
        uint32_t SPI2_Error_Counter;
        uint32_t SPI_Transfer_Timeout_Counter;
        uint32_t SPI_Recovery_Counter;
        uint32_t Gyro_Queue_Drop_Count;
        uint32_t Gyro_FIFO_Overrun_Count;
        uint32_t Gyro_Outlier_Counter;
        uint32_t Accel_Update_Rejected_Counter;
        uint32_t Timestamp_Anomaly_Counter;
        uint32_t VQF_Reset_Counter;
    } Struct_BMI088_Health_Snapshot;

    typedef struct Struct_BMI088_Euler_Telemetry
    {
        volatile float Yaw_rad;
        volatile float Pitch_rad;
        volatile float Roll_rad;
    } Struct_BMI088_Euler_Telemetry;

    typedef enum Enum_BMI088_Sensor
    {
        BMI088_SENSOR_ACCEL,
        BMI088_SENSOR_GYRO,
        BMI088_SENSOR_TEMPERATURE,
        BMI088_SENSOR_COUNT,
    } Enum_BMI088_Sensor;

    typedef enum Enum_BMI088_SPI_State
    {
        BMI088_SPI_STATE_IDLE,
        BMI088_SPI_STATE_STARTING,
        BMI088_SPI_STATE_COMPLETED_DURING_START,
        BMI088_SPI_STATE_IN_FLIGHT,
        BMI088_SPI_STATE_RECOVERING,
        BMI088_SPI_STATE_RECOVERY_PENDING,
    } Enum_BMI088_SPI_State;

    typedef struct Struct_BMI088
    {
        Struct_BMI088_Accel BMI088_Accel;
        Struct_BMI088_Gyro BMI088_Gyro;
        bool Calibration_Configured;
        bool Mount_Configured;
        bool VQF_Configured;
        bool Defaults_Loaded;

        Struct_SPI_Manage_Object *SPI_Manage_Object;

        Struct_BMI088_Calibration Calibration;
        Struct_Mat3_f32 Matrix_Mount_Rotation;
        Struct_Mat3_f32 Matrix_Accel_Transform;
        Struct_Vec3_f32 Vector_Accel_Bias_Body_G;
        Struct_Vec3_f32 Vector_Gyro_Zero_Offset;

        Struct_BMI088_VQF_Config VQF_Config;
        uint64_t Accel_Interval_Us;
        Struct_Filter_VQF Filter_VQF;
        uint32_t VQF_Reset_Counter;
        uint64_t VQF_Pre_Timestamp;
        Struct_BMI088_Health_Snapshot Health_Snapshot;
        bool Health_Snapshot_Valid;
        Struct_BMI088_Euler_Telemetry Euler_Telemetry;

        volatile bool Init_Finished_Flag;
        uint8_t SPI_State;
        uint8_t Active_Sensor;
        uint8_t Next_Sensor;
        uint64_t Ready_Timestamps[BMI088_SENSOR_COUNT];
        uint64_t Active_Ready_Timestamp;
        uint32_t SPI_State_Since_Low32;
        uint64_t Accel_Update_Timestamp;
        uint64_t Accel_Update_Ready_Timestamp;
        uint64_t Gyro_FIFO_Last_Fallback_Poll_Timestamp;

        Struct_Vec3_f32 Vector_Pending_Accel;
        uint64_t Pending_Accel_Timestamp;
        bool Accel_Observation_Pending;
        bool Pending_Accel_Valid;

        float D_T;
        Struct_Vec3_f32 Vector_Original_Accel;
        Struct_Vec3_f32 Vector_Original_Gyro;
        Struct_Vec3_f32 Vector_Fixed_Corrected_Gyro;
        Struct_Vec3_f32 Vector_Euler_Angle;
        Struct_Mat3_f32 Matrix_Rotation;
        Struct_Vec4_f32 Vector_Axis_Angle;
        Struct_Quaternion_f32 Quarternion;
        Struct_Vec3_f32 Vector_Accel_Body;
        Struct_Vec3_f32 Vector_Gyro_Body;
        Struct_Vec3_f32 Vector_Accel;
        Struct_Vec3_f32 Vector_Gyro;

        float Accel_Norm;
        uint32_t Accel_Update_Result;
        uint32_t Accel_Update_Attempt_Counter;
        uint32_t Accel_Update_Rejected_Counter;

        uint32_t SPI_Recovery_Counter;
        uint32_t SPI_Transfer_Timeout_Counter;
        uint32_t SPI_Accel_Timeout_Counter;
        uint32_t SPI_Gyro_Timeout_Counter;
        uint32_t SPI_Temperature_Timeout_Counter;
        uint8_t SPI_Recovery_Pending_Reason;
        uint8_t SPI_Recovery_Last_Reason;
        uint32_t Sensor_Ready_Gap_Counter;
        uint32_t Timestamp_Anomaly_Counter;
        uint64_t Calculating_Time;
    } Struct_BMI088;

    extern Struct_BMI088 BSP_BMI088;
    /** 首次使用可声明为零初始化；只有在设备停止时才可重置整个实例。 */
    void BMI088_Default(Struct_BMI088 *self);
    void BMI088_Calibration_Default(Struct_BMI088_Calibration *calibration);
    void BMI088_VQF_Config_Default(Struct_BMI088_VQF_Config *config);
    /** 初始化前设置 VQF 名义周期与融合参数。 */
    void BMI088_Set_VQF_Config(Struct_BMI088 *self, const Struct_BMI088_VQF_Config *config);
    /** 初始化前设置加速度计仿射校准、零偏及陀螺仪固定零偏，与加热使能独立。 */
    bool BMI088_Set_Calibration(Struct_BMI088 *self, const Struct_BMI088_Calibration *calibration);
    /** 初始化前设置传感器系到车体系的右手旋转，要求 RᵀR=I 且 det(R)=+1。 */
    bool BMI088_Set_Mount_Rotation(Struct_BMI088 *self, const Struct_Mat3_f32 *rotation_matrix);
    bool BMI088_Init(Struct_BMI088 *self);
    void BMI088_SPI_RxCpltCallback(Struct_BMI088 *self);
    void BMI088_EXTI_Flag_Callback(Struct_BMI088 *self, uint16_t GPIO_Pin);
    void BMI088_Calculate_128ms(Struct_BMI088 *self);
    void BMI088_Service_1ms(Struct_BMI088 *self);
    /** 中断传 false 只提交传输；任务传 true 处理超时和退避后的重试。 */
    void BMI088_Service_Transfer(Struct_BMI088 *self, bool Allow_Recovery);
    void BMI088_Calculate(Struct_BMI088 *self);
    void BMI088_Publish_Health_And_Telemetry(Struct_BMI088 *self);
    bool BMI088_Get_Health_Snapshot(const Struct_BMI088 *self, Struct_BMI088_Health_Snapshot *snapshot, uint64_t *sample_us);

    static inline Struct_Vec3_f32 BMI088_Get_Original_Accel(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Original_Accel;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Original_Gyro(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Original_Gyro;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Fixed_Corrected_Gyro(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Fixed_Corrected_Gyro;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Fixed_Gyro_Offset(const Struct_BMI088 *self)
    {
        return self->Vector_Gyro_Zero_Offset;
    }

    static inline Struct_BMI088_Calibration BMI088_Get_Calibration(const Struct_BMI088 *self)
    {
        if (self->Calibration_Configured)
            return self->Calibration;
        Struct_BMI088_Calibration calibration;
        BMI088_Calibration_Default(&calibration);
        return calibration;
    }

    static inline Struct_Mat3_f32 BMI088_Get_Mount_Rotation(const Struct_BMI088 *self)
    {
        return self->Mount_Configured ? self->Matrix_Mount_Rotation : Mat3_Identity();
    }

    static inline Struct_Vec3_f32 BMI088_Get_Euler_Angle(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Euler_Angle;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Mat3_f32 BMI088_Get_Rotation_Matrix(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Mat3_f32 copy = self->Matrix_Rotation;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec4_f32 BMI088_Get_Axis_Angle(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec4_f32 copy = self->Vector_Axis_Angle;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Quaternion_f32 BMI088_Get_Quaternion(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Quaternion_f32 copy = self->Defaults_Loaded ? self->Quarternion : Quaternion_Identity();
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Accel_Body(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Accel_Body;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Gyro_Body(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Gyro_Body;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Accel(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Accel;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline Struct_Vec3_f32 BMI088_Get_Gyro(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 copy = self->Vector_Gyro;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline float BMI088_Get_Accel_Norm(const Struct_BMI088 *self)
    {
        return self->Accel_Norm;
    }

    static inline uint32_t BMI088_Get_Accel_Update_Result(const Struct_BMI088 *self)
    {
        return self->Accel_Update_Result;
    }

    static inline uint32_t BMI088_Get_Accel_Update_Rejected_Counter(const Struct_BMI088 *self)
    {
        return self->Accel_Update_Rejected_Counter;
    }

    static inline uint32_t BMI088_Get_Accel_Update_Attempt_Counter(const Struct_BMI088 *self)
    {
        return self->Accel_Update_Attempt_Counter;
    }

    static inline uint32_t BMI088_Get_SPI_Recovery_Counter(const Struct_BMI088 *self)
    {
        return self->SPI_Recovery_Counter;
    }

    static inline uint32_t BMI088_Get_SPI_Transfer_Timeout_Counter(const Struct_BMI088 *self)
    {
        return self->SPI_Transfer_Timeout_Counter;
    }

    static inline uint32_t BMI088_Get_SPI_Accel_Timeout_Counter(const Struct_BMI088 *self)
    {
        return self->SPI_Accel_Timeout_Counter;
    }

    static inline uint32_t BMI088_Get_SPI_Gyro_Timeout_Counter(const Struct_BMI088 *self)
    {
        return self->SPI_Gyro_Timeout_Counter;
    }

    static inline uint32_t BMI088_Get_SPI_Temperature_Timeout_Counter(const Struct_BMI088 *self)
    {
        return self->SPI_Temperature_Timeout_Counter;
    }

    static inline uint8_t BMI088_Get_SPI_Recovery_Last_Reason(const Struct_BMI088 *self)
    {
        return self->SPI_Recovery_Last_Reason;
    }

    static inline uint32_t BMI088_Get_Sensor_Ready_Gap_Counter(const Struct_BMI088 *self)
    {
        return self->Sensor_Ready_Gap_Counter;
    }

    static inline uint32_t BMI088_Get_Timestamp_Anomaly_Counter(const Struct_BMI088 *self)
    {
        return self->Timestamp_Anomaly_Counter;
    }

    static inline float BMI088_Get_D_T(const Struct_BMI088 *self)
    {
        return self->Defaults_Loaded ? self->D_T : 0.0005f;
    }

    static inline uint64_t BMI088_Get_Last_Sample_Timestamp_Us(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const uint64_t copy = self->VQF_Pre_Timestamp;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline uint64_t BMI088_Get_Calculating_Time(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const uint64_t copy = self->Calculating_Time;
        SYS_Exit_Critical(primask);
        return copy;
    }

    static inline uint32_t BMI088_Get_VQF_Reset_Counter(const Struct_BMI088 *self)
    {
        return self->VQF_Reset_Counter;
    }

    static inline Struct_Vec3_f32 BMI088_Get_VQF_Gyro_Bias(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 bias = Filter_VQF_Get_Bias_Estimate(&self->Filter_VQF);
        SYS_Exit_Critical(primask);
        return bias;
    }

    static inline float BMI088_Get_VQF_Gyro_Bias_Sigma(const Struct_BMI088 *self)
    {
        return Filter_VQF_Get_Bias_Sigma(&self->Filter_VQF);
    }

    static inline bool BMI088_Get_VQF_Rest_Detected(const Struct_BMI088 *self)
    {
        return Filter_VQF_Get_Rest_Detected(&self->Filter_VQF);
    }

    static inline Struct_Vec2_f32 BMI088_Get_VQF_Relative_Rest_Deviation(const Struct_BMI088 *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec2_f32 deviation =
            Filter_VQF_Get_Relative_Rest_Deviation(&self->Filter_VQF);
        SYS_Exit_Critical(primask);
        return deviation;
    }

    static inline float BMI088_Get_VQF_Accel_Correction_Rate(const Struct_BMI088 *self)
    {
        return Filter_VQF_Get_Last_Accel_Correction_Rate(&self->Filter_VQF);
    }

    /************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
    static inline bool BMI088_Is_Initialized(const Struct_BMI088 *self)
    {
        return self->Init_Finished_Flag;
    }

    static inline const Struct_BMI088_Euler_Telemetry *BMI088_Get_Euler_Telemetry(const Struct_BMI088 *self)
    {
        return &self->Euler_Telemetry;
    }
    void BMI088_TIM_128ms_Calculate_PeriodElapsedCallback(void);
    void BMI088_TIM_1ms_Service_PeriodElapsedCallback(void);

#ifdef __cplusplus
}
#endif

#endif
