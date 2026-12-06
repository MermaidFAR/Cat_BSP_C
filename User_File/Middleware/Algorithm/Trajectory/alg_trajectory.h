/**
 * @file alg_trajectory.h
 * @author zzm
 * @brief 单轴三阶在线轨迹生成器
 */

#ifndef ALG_TRAJECTORY_H
#define ALG_TRAJECTORY_H

/* Includes ------------------------------------------------------------------*/

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

typedef enum Enum_Trajectory_Status
{
    TRAJECTORY_UNINITIALIZED = 0,
    TRAJECTORY_RUNNING,
    TRAJECTORY_FINISHED,
    TRAJECTORY_ERROR,
} Enum_Trajectory_Status;

typedef struct Struct_Trajectory_State
{
    double Position;
    double Velocity;
    double Acceleration;
} Struct_Trajectory_State;

typedef struct Struct_Trajectory_Segment
{
    double Duration;
    double Jerk;
} Struct_Trajectory_Segment;

typedef struct Struct_Trajectory_Profile
{
    Struct_Trajectory_Segment Segment[7];
    double End_Position;
    double End_Velocity;
    uint8_t Length;
} Struct_Trajectory_Profile;

typedef enum Enum_Trajectory_Target
{
    TRAJECTORY_TARGET_POSITION = 0,
    TRAJECTORY_TARGET_VELOCITY,
} Enum_Trajectory_Target;

/**
 * @brief Reusable, 速度/加速度/jerk 对称限幅的单轴轨迹
 * @details 同一对象由一个控制上下文调用, 周期与 D_T 一致。
 * 位置目标以零速度、零加速度结束; 速度目标到达后保持匀速。
 * 改目标在下一周期从当前规划状态接续, 重复目标不重规划。
 * 无位置硬边界限制, 允许必要的越过与反向; 按对称加加速度约束生成平滑轨迹。
 * 接口使用 float, 内部用 double 计算段时间和积分, 减少重规划误差。
 */
typedef struct Struct_Trajectory
{
    double Velocity_Max;
    double Acceleration_Max;
    double Jerk_Max;
    double D_T;

    Struct_Trajectory_State State;
    Struct_Trajectory_State Segment_Start;
    Struct_Trajectory_Profile Profile;
    double Segment_Time;
    uint8_t Segment_Index;

    double Target;
    Enum_Trajectory_Target Target_Type;
    bool Target_Changed;
    Enum_Trajectory_Status Status;
} Struct_Trajectory;

bool Trajectory_Init(Struct_Trajectory *self, float velocity_max, float acceleration_max, float jerk_max,
                     float d_t);
bool Trajectory_Reset(Struct_Trajectory *self, float position, float velocity, float acceleration);
bool Trajectory_Set_Target_Position(Struct_Trajectory *self, float position);
bool Trajectory_Set_Target_Velocity(Struct_Trajectory *self, float velocity);
Enum_Trajectory_Status Trajectory_TIM_Calculate_PeriodElapsedCallback(Struct_Trajectory *self);
float Trajectory_Get_Position(const Struct_Trajectory *self);
float Trajectory_Get_Velocity(const Struct_Trajectory *self);
float Trajectory_Get_Acceleration(const Struct_Trajectory *self);
Enum_Trajectory_Status Trajectory_Get_Status(const Struct_Trajectory *self);

typedef struct Struct_Trajectory_Config
{
    float Velocity_Max;
    float Acceleration_Max;
    float Jerk_Max;
    float D_T;
} Struct_Trajectory_Config;

void Trajectory_Default_Config(Struct_Trajectory_Config *config);

#ifdef __cplusplus
}
#endif

#endif
