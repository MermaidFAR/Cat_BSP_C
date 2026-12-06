/**
 * @file bsp_bmi088_accel.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief BMI088组件之加速度计, 内含加热电阻
 * @version 0.1
 * @date 2025-08-14 0.1 新建文档
 *
 * @copyright USTC-RoboWalker (c) 2025
 *
 */

#ifndef BSP_BMI088_ACCEL_H
#define BSP_BMI088_ACCEL_H

/* Includes ------------------------------------------------------------------*/

#include "alg_basic.h"
#include "alg_pid.h"
#include "bsp_bmi088_accel_register.h"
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
     * @brief 加速度计量程枚举类型
     *
     */
    typedef enum Enum_BSP_BMI088_Accel_Range
    {
        BMI088_ACCEL_RANGE_3G = 0x00,
        BMI088_ACCEL_RANGE_6G,
        BMI088_ACCEL_RANGE_12G,
        BMI088_ACCEL_RANGE_24G,
    } Enum_BSP_BMI088_Accel_Range;

    typedef struct Struct_BMI088_Accel_Temperature_State
    {
        float Temperature;
        uint64_t Now_Timestamp_Us;
        uint64_t Last_Valid_Timestamp_Us;
        uint32_t Age_Us;
        uint32_t Stale_Counter;
        uint32_t Heater_PWM_Compare;
        bool Data_Valid;
    } Struct_BMI088_Accel_Temperature_State;

    /**
     * @brief Specialized, 加速度计
     *
     */

    typedef struct Struct_BMI088_Accel
    {
        Struct_PID PID_Temperature;

        // 初始化相关常量

        // 绑定的SPI
        Struct_SPI_Manage_Object *SPI_Manage_Object;
        // 片选绑定的GPIO
        GPIO_TypeDef *CS_GPIO_Port;
        uint16_t CS_Pin;
        GPIO_PinState Activate_Pin_State;
        // 加热电阻绑定的定时器
        TIM_HandleTypeDef *htim;
        uint32_t TIM_Channel;

        // 内部变量

        // 寄存器结构体
        Struct_BMI088_Accel_Register Register;

        // 加热电阻预热时间戳
        bool Heater_Preheat_Finished_Flag;

        // 读变量

        // 当前温度
        volatile float Now_Temperature;
        float Temperature_Rebase_Candidate;
        volatile uint64_t Temperature_Last_Valid_Timestamp;
        uint8_t Temperature_Rebase_Count;
        volatile bool Temperature_Valid_Flag;
        volatile bool Temperature_Stale_Latched;
        volatile uint32_t Heater_PWM_Compare;
        uint32_t Temperature_Outlier_Counter;
        uint32_t Temperature_Stale_Counter;
        uint32_t Accel_Invalid_Counter;
        // 当前加速度是否有效
        bool Valid_Flag;
        // 当前加速度
        Struct_Vec3_f32 Vector_Raw_Accel;

        // 读写变量

        // 加热电阻使能
        bool Heater_Enable;
    } Struct_BMI088_Accel;

    extern const float GRAVITY_ACCELERATION;
    uint32_t BMI088_Accel_Get_Temperature_Outlier_Counter(const Struct_BMI088_Accel *self);
    uint32_t BMI088_Accel_Get_Accel_Invalid_Counter(const Struct_BMI088_Accel *self);
    uint32_t BMI088_Accel_Get_Temperature_Stale_Counter(const Struct_BMI088_Accel *self);
    bool BMI088_Accel_Get_Temperature_Valid_Flag(const Struct_BMI088_Accel *self);
    uint32_t BMI088_Accel_Get_Temperature_Age_Us(const Struct_BMI088_Accel *self);
    Struct_BMI088_Accel_Temperature_State BMI088_Accel_Get_Temperature_State(const Struct_BMI088_Accel *self);
    void BMI088_Accel_Default(Struct_BMI088_Accel *self);
    bool BMI088_Accel_Init(Struct_BMI088_Accel *self, bool heater_enable);
    void BMI088_Accel_SPI_RxCpltCallback(Struct_BMI088_Accel *self);
    uint8_t BMI088_Accel_SPI_Request_Accel(Struct_BMI088_Accel *self);
    uint8_t BMI088_Accel_SPI_Request_Temperature(Struct_BMI088_Accel *self);
    void BMI088_Accel_TIM_128ms_Heater_PID_PeriodElapsedCallback(Struct_BMI088_Accel *self);

    /**
     * @brief 获取当前温度
     *
     * @return 当前温度
     */
    static inline float BMI088_Accel_Get_Now_Temperature(const Struct_BMI088_Accel *self)
    {
        return (self->Now_Temperature);
    }

    /**
     * @brief 获取当前加速度是否有效
     *
     * @return 当前加速度是否有效
     */
    static inline bool BMI088_Accel_Get_Valid_Flag(const Struct_BMI088_Accel *self)
    {
        return (self->Valid_Flag);
    }

    /**
     * @brief 获取当前加速度原始数据
     *
     * @return 当前加速度原始数据
     */
    static inline Struct_Vec3_f32 BMI088_Accel_Get_Raw_Accel(const Struct_BMI088_Accel *self)
    {
        const uint32_t primask = SYS_Enter_Critical();
        const Struct_Vec3_f32 accel = self->Vector_Raw_Accel;
        SYS_Exit_Critical(primask);
        return accel;
    }

    /**
     * @brief 获取加热电阻使能
     *
     * @return 加热电阻使能
     */
    static inline bool BMI088_Accel_Get_Heater_Enable(const Struct_BMI088_Accel *self)
    {
        return (self->Heater_Enable);
    }

    static inline uint32_t BMI088_Accel_Get_Heater_PWM_Compare(const Struct_BMI088_Accel *self)
    {
        return (self->Heater_PWM_Compare);
    }

    /**
     * @brief 设置加热电阻使能
     *
     * @param heater_enable 加热电阻使能
     */
    static inline void BMI088_Accel_Set_Heater_Enable(Struct_BMI088_Accel *self, bool heater_enable)
    {
        self->Heater_Enable = heater_enable;
    }

#ifdef __cplusplus
}
#endif

#endif
