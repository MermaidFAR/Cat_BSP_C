/**
 * @file dji_motor.h
 * @author Kylin-6
 * @brief DJI 电机控制与分组发送
 * @date 2026-09-13
 * @note zzm 维护与完善
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

/* Includes ------------------------------------------------------------------*/

#include "alg_pid.h"
#include "bsp_can.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros ------------------------------------------------------------*/

#define DJI_MOTOR_MAX_MOTORS 24

/* Exported types -------------------------------------------------------------*/

typedef enum Enum_DJIMotor_Type
{
    DJI_MOTOR_TYPE_M2006,
    DJI_MOTOR_TYPE_M3508,
    DJI_MOTOR_TYPE_GM6020,
} Enum_DJIMotor_Type;

/** @brief 电调协议控制方式；VOLTAGE 仅供 GM6020 使用，指令均为协议原始量。 */
typedef enum Enum_DJIMotor_Control_Mode
{
    DJI_MOTOR_CONTROL_CURRENT,
    DJI_MOTOR_CONTROL_VOLTAGE,
} Enum_DJIMotor_Control_Mode;

/** @brief close_loop 按位组合启用的环，outer_loop 选择单个控制入口。 */
typedef enum Enum_DJIMotor_Loop
{
    DJI_MOTOR_OPEN_LOOP = 0,
    DJI_MOTOR_CURRENT_LOOP = 1 << 0,
    DJI_MOTOR_SPEED_LOOP = 1 << 1,
    DJI_MOTOR_ANGLE_LOOP = 1 << 2,
} Enum_DJIMotor_Loop;

typedef enum Enum_DJIMotor_Feedback
{
    DJI_MOTOR_FEEDBACK_MOTOR,
    DJI_MOTOR_FEEDBACK_EXTERNAL,
} Enum_DJIMotor_Feedback;

/**
 * @brief 电机配置；外部反馈和前馈仅保存指针，所指变量须在使用期间有效。
 * @note Init 成功后默认使能，收到有效反馈后才允许计算非零指令。
 */
typedef struct Struct_DJIMotor_Init_Config
{
    FDCAN_HandleTypeDef *hfdcan; // 已初始化的 CAN 总线
    uint8_t can_id;              // 电机编号，M2006/M3508 为 1~8，GM6020 为 1~7；不是报文 ID
    Enum_DJIMotor_Type motor_type;
    uint8_t close_loop;            // 按位或组合 DJI_MOTOR_xxx_LOOP；0 表示无闭环
    Enum_DJIMotor_Loop outer_loop; // 选择目标入口；已启用的电流环仍会执行
    PID_InitTypeDef current_pid;   // 电流原始值闭环，各启用环的 D_T 须与 Control 周期一致
    PID_InitTypeDef speed_pid;     // 速度闭环，内置反馈为输出侧 rad/s
    PID_InitTypeDef angle_pid;     // 角度闭环，内置反馈为输出侧累计 rad
    Enum_DJIMotor_Control_Mode control_mode;
    float gear_ratio;             // 转子/输出轴传动比；非正数或无效值使用型号默认值
    uint32_t feedback_timeout_ms; // 反馈超时阈值，须大于 0；Control/Send 检查时清零超时指令
    bool reverse;                 // 同时反转内置运动反馈和输出指令，current_raw 保留报文符号
    Enum_DJIMotor_Feedback angle_feedback;
    Enum_DJIMotor_Feedback speed_feedback;
    const float *external_angle;      // 外部角度反馈，rad，调用者统一零点和正方向
    const float *external_speed;      // 外部速度反馈，rad/s，调用者统一正方向
    const float *current_feedforward; // 电流环目标前馈；无电流环时为最终协议指令前馈
    const float *speed_feedforward;   // 速度环目标前馈，rad/s；未执行速度环时不使用
} Struct_DJIMotor_Init_Config;

typedef struct Struct_DJIMotor_Feedback
{
    uint16_t encoder;                     // 协议原始编码器值，0~8191
    float rotor_angle;                    // 转子侧单圈角度，rad，含方向配置
    float rotor_total_angle;              // 转子侧累计角度，rad
    float rotor_speed;                    // 转子侧滤波速度，rad/s
    float output_angle;                   // 输出侧单圈对应角度，rad
    float output_total_angle;             // 输出侧累计角度，rad
    float output_speed;                   // 输出侧速度，rad/s
    float rotor_angle_degree;             // 转子侧单圈角度，deg
    float rotor_total_angle_degree;       // 转子侧累计角度，deg
    float rotor_speed_degree_per_second;  // 转子侧速度，deg/s
    float output_angle_degree;            // 输出侧单圈对应角度，deg
    float output_total_angle_degree;      // 输出侧累计角度，deg
    float output_speed_degree_per_second; // 输出侧速度，deg/s
    int16_t current_raw;                  // 协议原始电流值，不是 A
    uint8_t temperature;                  // 温度，摄氏度；M2006 不提供
} Struct_DJIMotor_Feedback;

void DJIMotor_Default_Config(Struct_DJIMotor_Init_Config *cfg);

typedef struct Struct_DJIMotor
{
    Struct_DJIMotor_Feedback feedback;
    volatile uint64_t last_feedback_timestamp_us;
    volatile bool online; // 有效反馈置位，Control/Send 检查超时后清除
    Struct_PID current_pid;
    Struct_PID speed_pid;
    Struct_PID angle_pid;
    FDCAN_HandleTypeDef *hfdcan;
    uint32_t rx_id;
    uint8_t group;
    uint8_t slot;
    uint8_t close_loop;
    Enum_DJIMotor_Loop outer_loop;
    Enum_DJIMotor_Feedback angle_feedback;
    Enum_DJIMotor_Feedback speed_feedback;
    const float *external_angle;
    const float *external_speed;
    const float *current_feedforward;
    const float *speed_feedforward;
    float reference;
    float command_limit;
    uint64_t command_timestamp_us;
    float gear_ratio;
    uint64_t feedback_timeout_us;
    bool has_temperature;
    bool reverse;
    bool enabled;
    bool initialized;
    bool feedback_initialized;
    uint16_t last_encoder;
    int32_t total_round;
} Struct_DJIMotor;

typedef struct Struct_DJIMotor_Group
{
    Struct_DJIMotor *motors[4];
    uint8_t motor_count;
    uint8_t physical_group;
    bool initialized;
} Struct_DJIMotor_Group;

bool DJIMotor_Init(Struct_DJIMotor *self, const Struct_DJIMotor_Init_Config *config);
void DJIMotor_SetRef(Struct_DJIMotor *self, float ref);
void DJIMotor_SetRef_Degree(Struct_DJIMotor *self, float ref);
void DJIMotor_Enable(Struct_DJIMotor *self);
void DJIMotor_Set_Outer_Loop(Struct_DJIMotor *self, Enum_DJIMotor_Loop loop);
uint64_t DJIMotor_Get_Last_Feedback_Timestamp_Us(const Struct_DJIMotor *self);
void DJIMotor_Control(Struct_DJIMotor *self);
bool DJIMotor_Disable(Struct_DJIMotor *self);
bool DJIMotor_Set_Feedback_Source(Struct_DJIMotor *self, Enum_DJIMotor_Loop loop,
                                  Enum_DJIMotor_Feedback source, const float *external_value);
bool DJIMotor_Group_Init(Struct_DJIMotor_Group *self, Struct_DJIMotor *motor1, Struct_DJIMotor *motor2,
                         Struct_DJIMotor *motor3, Struct_DJIMotor *motor4);
void DJIMotor_Group_SetRef(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3, float ref4);
void DJIMotor_Group_SetRef_Degree(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3,
                                  float ref4);
void DJIMotor_Group_Update(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3, float ref4);
void DJIMotor_Group_Control(Struct_DJIMotor_Group *self);
bool DJIMotor_Group_Control_With_Ref(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3,
                                     float ref4);
bool DJIMotor_Group_Control_Degree(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3,
                                   float ref4);
bool DJIMotor_Group_Send(Struct_DJIMotor_Group *self);
void DJIMotor_Group_Enable(Struct_DJIMotor_Group *self);
bool DJIMotor_Group_Disable(Struct_DJIMotor_Group *self);

#ifdef __cplusplus
}
#endif

#endif
