/**
 * @file bsp_bmi088_gyro.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之陀螺仪
 * @version 0.1
 * @date 2025-08-19 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_BMI088_GYRO_H
#define BSP_BMI088_GYRO_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include "bsp_bmi088_gyro_register.h"
#include "bsp_spi.h"
#include "stm32h7xx_hal.h"
#include "sys_critical.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* Exported macros -----------------------------------------------------------*/

    /* Exported types ------------------------------------------------------------*/

    /**
     * @brief 陀螺仪量程枚举类型
     *
     */
    typedef enum Enum_BSP_BMI088_Gyro_Range
    {
        BMI088_GYRO_RANGE_2000DPS = 0x00,
        BMI088_GYRO_RANGE_1000DPS,
        BMI088_GYRO_RANGE_500DPS,
        BMI088_GYRO_RANGE_250DPS,
        BMI088_GYRO_RANGE_125DPS,
    } Enum_BSP_BMI088_Gyro_Range;

    typedef enum Enum_BSP_BMI088_Gyro_SPI_Result
    {
        BMI088_GYRO_SPI_RESULT_NONE = 0U,
        BMI088_GYRO_SPI_RESULT_SAMPLES_QUEUED = 1U << 0,
        BMI088_GYRO_SPI_RESULT_FOLLOWUP_REQUIRED = 1U << 1,
    } Enum_BSP_BMI088_Gyro_SPI_Result;

    typedef struct Struct_BMI088_Gyro_Sample
    {
        uint64_t Timestamp_Us;
        float Gyro_Rad_S[3];
        uint32_t Sequence;
        uint8_t Valid;
        uint8_t Reserved[3];
    } Struct_BMI088_Gyro_Sample;

    /**
     * @brief Specialized, 陀螺仪
     *
     */
    typedef enum Enum_BMI088_Gyro_FIFO_Request
    {
        BMI088_GYRO_FIFO_REQUEST_STATUS = 0U,
        BMI088_GYRO_FIFO_REQUEST_DATA,
    } Enum_BMI088_Gyro_FIFO_Request;

#define BMI088_GYRO_SAMPLE_QUEUE_CAPACITY (128U)

    typedef struct Struct_BMI088_Gyro
    {
        // 初始化相关常量

        // 绑定的SPI
        Struct_SPI_Manage_Object *SPI_Manage_Object;
        // 片选绑定的GPIO
        GPIO_TypeDef *CS_GPIO_Port;
        uint16_t CS_Pin;
        GPIO_PinState Activate_Pin_State;

        // 内部变量

        // 寄存器结构体
        Struct_BMI088_Gyro_Register Register;

        // 读变量

        // 当前陀螺仪是否有效
        bool Valid_Flag;
        // 当前角速度
        Struct_Vec3_f32 Vector_Raw_Gyro;

        Struct_BMI088_Gyro_Sample Sample_Queue[BMI088_GYRO_SAMPLE_QUEUE_CAPACITY];
        volatile uint16_t Sample_Queue_Head;
        volatile uint16_t Sample_Queue_Tail;
        uint16_t Sample_Queue_High_Watermark;

        uint8_t FIFO_Request;
        uint8_t FIFO_Pending_Frame_Count;
        uint8_t FIFO_Requested_Frame_Count;
        uint8_t FIFO_Batch_Total_Frame_Count;
        uint8_t FIFO_Batch_Processed_Frame_Count;
        uint8_t FIFO_Previous_Batch_Frame_Count;
        uint64_t FIFO_Batch_Anchor_Timestamp_Us;
        uint64_t FIFO_Previous_Anchor_Timestamp_Us;
        uint64_t FIFO_Last_Interrupt_Timestamp_Us;
        uint64_t FIFO_Last_Handled_Interrupt_Timestamp_Us;
        uint64_t FIFO_Last_Enqueued_Timestamp_Us;
        float FIFO_Sample_Period_Us;
        float FIFO_Batch_Sample_Period_Us;
        bool FIFO_Overrun_Latched;
        uint32_t FIFO_Sample_Sequence;
        uint32_t FIFO_Interrupt_Count;
        uint32_t FIFO_Status_Read_Count;
        uint32_t FIFO_Frame_Read_Count;
        uint32_t Outlier_Counter;
        uint32_t FIFO_Overrun_Count;
        uint32_t FIFO_Spurious_Interrupt_Count;
        uint32_t FIFO_Followup_Request_Count;
        uint32_t Sample_Queue_Enqueue_Count;
        uint32_t Sample_Queue_Consume_Count;
        uint32_t Sample_Queue_Drop_Count;

        // 写变量

        // 读写变量
    } Struct_BMI088_Gyro;

#define BMI088_GYRO_SAMPLE_QUEUE_MASK (BMI088_GYRO_SAMPLE_QUEUE_CAPACITY - 1U)
    uint32_t BMI088_Gyro_Get_Outlier_Counter(const Struct_BMI088_Gyro *self);
    void BMI088_Gyro_Notify_FIFO_Interrupt(Struct_BMI088_Gyro *self, uint64_t timestamp_us);
    bool BMI088_Gyro_Pop_Sample(Struct_BMI088_Gyro *self, Struct_BMI088_Gyro_Sample *sample);
    void BMI088_Gyro_Default(Struct_BMI088_Gyro *self);
    bool BMI088_Gyro_Init(Struct_BMI088_Gyro *self);
    void BMI088_Gyro_Start_FIFO_Acquisition(Struct_BMI088_Gyro *self);
    uint8_t BMI088_Gyro_SPI_RxCallback(Struct_BMI088_Gyro *self, uint64_t ready_timestamp_us);
    uint8_t BMI088_Gyro_SPI_Request_Gyro(Struct_BMI088_Gyro *self);

    /**
     * @brief 获取当前陀螺仪是否有效
     *
     * @return 当前陀螺仪是否有效
     */
    static inline bool BMI088_Gyro_Get_Valid_Flag(const Struct_BMI088_Gyro *self)
    {
        return (self->Valid_Flag);
    }

    /**
     * @brief 获取当当前陀螺仪原始数据
     *
     * @return 当前陀螺仪原始数据
     */
    static inline Struct_Vec3_f32 BMI088_Gyro_Get_Raw_Gyro(const Struct_BMI088_Gyro *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 gyro = self->Vector_Raw_Gyro;
        SYS_Exit_Critical(primask);
        return gyro;
    }

    static inline uint16_t BMI088_Gyro_Get_Queue_Depth(const Struct_BMI088_Gyro *self)
    {
        return (uint16_t) ((self->Sample_Queue_Head - self->Sample_Queue_Tail) &
                           BMI088_GYRO_SAMPLE_QUEUE_MASK);
    }

    static inline uint16_t BMI088_Gyro_Get_Queue_High_Watermark(const Struct_BMI088_Gyro *self)
    {
        return self->Sample_Queue_High_Watermark;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Interrupt_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Interrupt_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Status_Read_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Status_Read_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Frame_Read_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Frame_Read_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Overrun_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Overrun_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Spurious_Interrupt_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Spurious_Interrupt_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_FIFO_Followup_Request_Count(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Followup_Request_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_Queue_Enqueue_Count(const Struct_BMI088_Gyro *self)
    {
        return self->Sample_Queue_Enqueue_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_Queue_Consume_Count(const Struct_BMI088_Gyro *self)
    {
        return self->Sample_Queue_Consume_Count;
    }

    static inline uint32_t BMI088_Gyro_Get_Queue_Drop_Count(const Struct_BMI088_Gyro *self)
    {
        return self->Sample_Queue_Drop_Count;
    }

    static inline float BMI088_Gyro_Get_FIFO_Sample_Period_Us(const Struct_BMI088_Gyro *self)
    {
        return self->FIFO_Sample_Period_Us;
    }

    static inline void BMI088_Gyro_Reset_Transfer_State(Struct_BMI088_Gyro *self)
    {
        self->FIFO_Request = BMI088_GYRO_FIFO_REQUEST_STATUS;
        self->FIFO_Pending_Frame_Count = 0U;
        self->FIFO_Requested_Frame_Count = 0U;
        self->FIFO_Batch_Total_Frame_Count = 0U;
        self->FIFO_Batch_Processed_Frame_Count = 0U;
    }

    static inline uint64_t BMI088_Gyro_Get_FIFO_Last_Interrupt_Timestamp_Us(const Struct_BMI088_Gyro *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const uint64_t timestamp_us = self->FIFO_Last_Interrupt_Timestamp_Us;
        SYS_Exit_Critical(primask);
        return timestamp_us;
    }

#ifdef __cplusplus
}
#endif

#endif
