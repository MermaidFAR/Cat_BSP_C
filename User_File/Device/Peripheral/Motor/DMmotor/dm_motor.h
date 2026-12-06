/**
 * @file dm_motor.h
 * @brief 达妙电机配置、控制接口与反馈数据。
 * @author Kylin-6
 * @note 原始驱动由 Kylin-6 在 PR #4 贡献，后续适配由 zzm 维护。
 */

#ifndef DMMOTOR_H
#define DMMOTOR_H

#include "bsp_can.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define DM_MOTOR_DEFAULT_FEEDBACK_TIMEOUT_MS 100

typedef enum Enum_DMMotor_Mode
{
    DM_MODE_MIT = 1,
    DM_MODE_POSITION_SPEED = 2,
    DM_MODE_SPEED = 3,
    DM_MODE_FORCE_POSITION = 4,
} Enum_DMMotor_Mode;

typedef struct Struct_DMMotor_Feedback
{
    uint8_t state;           // 协议状态码
    float position;          // 位置，rad，含方向配置
    float total_position;    // 累计位置，rad
    float velocity;          // 速度，rad/s
    float torque;            // 转矩，N*m
    float mos_temperature;   // MOS 温度，摄氏度
    float rotor_temperature; // 转子温度，摄氏度
} Struct_DMMotor_Feedback;

typedef enum Enum_DM_Mode_Submission
{
    DM_MODE_SUB_IDLE,
    DM_MODE_SUB_RETRY,
    DM_MODE_SUB_NEW_REQUEST,
    DM_MODE_SUB_CONFIRMED,
} Enum_DM_Mode_Submission;

typedef struct Struct_DMMotor_Init_Config
{
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t can_id;
    uint16_t master_id;
    Enum_DMMotor_Mode mode;
    bool reverse;
    float position_max;
    float velocity_max;
    float torque_max;
    uint32_t feedback_timeout_ms;
} Struct_DMMotor_Init_Config;

void DMMotor_Default_Config(Struct_DMMotor_Init_Config *cfg);

typedef struct Struct_DMMotor
{
    Struct_DMMotor_Feedback feedback;
    FDCAN_HandleTypeDef *hfdcan;
    uint8_t can_id;
    uint16_t master_id;
    volatile uint8_t mode;
    volatile uint32_t requested_mode;
    volatile bool mode_pending;
    volatile uint8_t mode_submission;
    volatile uint64_t mode_request_timestamp_us;
    bool reverse;
    float position_max;
    float velocity_max;
    float torque_max;
    uint64_t feedback_timeout_us;
    uint64_t last_feedback_timestamp_us;
    bool feedback_received;
    bool feedback_initialized;
    float last_position;
    int32_t total_round;
} Struct_DMMotor;

bool DMMotor_Init(Struct_DMMotor *self, const Struct_DMMotor_Init_Config *config);
bool DMMotor_Enable(Struct_DMMotor *self);
bool DMMotor_Disable(Struct_DMMotor *self);
bool DMMotor_ClearError(Struct_DMMotor *self);
bool DMMotor_SetZeroPosition(Struct_DMMotor *self);
bool DMMotor_SetMode(Struct_DMMotor *self, Enum_DMMotor_Mode new_mode);
void DMMotor_SetMIT(Struct_DMMotor *self, float position_rad, float velocity_rad_s, float kp, float kd,
                    float torque_nm);
void DMMotor_SetPositionSpeed(Struct_DMMotor *self, float position_rad, float velocity_rad_s);
void DMMotor_SetSpeed(Struct_DMMotor *self, float speed_rad_s);
void DMMotor_SetForcePosition(Struct_DMMotor *self, float position_rad, float velocity_limit_rad_s,
                              float current_limit_ratio);
void DMMotor_SetTorque(Struct_DMMotor *self, float torque_nm);

#ifdef __cplusplus
}
#endif

#endif
