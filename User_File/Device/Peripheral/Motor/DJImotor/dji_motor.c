/**
 * @file dji_motor.c
 * @author Kylin-6
 * @brief DJI 电机控制与分组发送
 * @date 2026-09-13
 * @note zzm 维护与完善
 */

/* Includes ------------------------------------------------------------------*/

#include "dji_motor.h"
#include "sys_critical.h"
#include "sys_health.h"
#include "sys_timestamp.h"
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

typedef struct Struct_DJIMotor_Tx_Group
{
    Struct_CAN_Tx_Msg message;         ///< 同一总线、同一发送 ID 共用一帧 8 字节报文。
    Struct_DJIMotor *slot_owner[4];    ///< 每台电机占两个字节，槽位由电机 ID 决定。
    Struct_DJIMotor_Group *send_owner; ///< 该物理报文绑定的逻辑组，避免重复组装管理。
    bool initialized;
} Struct_DJIMotor_Tx_Group;

typedef struct Struct_DJIMotor_Registration
{
    FDCAN_HandleTypeDef *hfdcan;
    uint32_t rx_id;
    bool used;
} Struct_DJIMotor_Registration;

/* Private variables ---------------------------------------------------------*/

#define DJI_MOTOR_PI 3.14159265358979323846f
static const float DJI_MOTOR_ENCODER_TO_RADIAN = 2.0f * DJI_MOTOR_PI / 8192.0f;
static const float DJI_MOTOR_RPM_TO_RADIAN_PER_SECOND = 2.0f * DJI_MOTOR_PI / 60.0f;
static const float DJI_MOTOR_RADIAN_TO_DEGREE = 180.0f / DJI_MOTOR_PI;
static const float DJI_MOTOR_ROTOR_SPEED_LPF_ALPHA = 0.85f; // 每帧反馈低通的旧值权重
enum
{
    DJI_MOTOR_MAX_GROUPS = 15
};

static Struct_DJIMotor_Tx_Group DJI_Motor_Tx_Groups[DJI_MOTOR_MAX_GROUPS];
static Struct_DJIMotor_Registration DJI_Motor_Registrations[DJI_MOTOR_MAX_MOTORS];

/* Private function declarations ---------------------------------------------*/

static bool DJI_Motor_Check_PID_Config(const PID_InitTypeDef *config);
static float DJI_Motor_Get_Default_Gear_Ratio(Enum_DJIMotor_Type type);
static bool DJI_Motor_Resolve_Protocol(Enum_DJIMotor_Type type, Enum_DJIMotor_Control_Mode mode,
                                       uint8_t can_id, uint32_t *rx_id, uint32_t *tx_id, uint8_t *slot,
                                       float *command_limit);
static int DJI_Motor_Find_Group(FDCAN_HandleTypeDef *hfdcan, uint32_t tx_id);
static int DJI_Motor_Find_Free_Registration(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_id);

static bool DJIMotor_Health_Probe(void *context, Struct_Sys_Health_Motor_Sample *sample);
static void DJIMotor_CAN_RxCpltCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *data, uint32_t len,
                                        void *context);
static void DJIMotor_Clear_Command(Struct_DJIMotor *self);
static bool DJIMotor_Check_Feedback_Timeout(Struct_DJIMotor *self);
static bool DJIMotor_Publish_Group(Struct_DJIMotor *self);

void DJIMotor_Default_Config(Struct_DJIMotor_Init_Config *cfg)
{
    *cfg =
        (Struct_DJIMotor_Init_Config){.control_mode = DJI_MOTOR_CONTROL_CURRENT, .feedback_timeout_ms = 20};
    PID_Default_Config(&cfg->angle_pid);
    PID_Default_Config(&cfg->speed_pid);
    PID_Default_Config(&cfg->current_pid);
}

/* Function prototypes -------------------------------------------------------*/

/** @brief 检查 PID 的固定计算周期，启用的控制环要求 D_T 为有限正数。 */
static bool DJI_Motor_Check_PID_Config(const PID_InitTypeDef *config)
{
    return config->D_T > 0.0f && !Basic_Math_Is_Invalid_Float(config->D_T);
}

static bool DJI_Motor_Valid_Outer_Loop(Enum_DJIMotor_Loop loop, uint8_t enabled_loops)
{
    return loop == DJI_MOTOR_OPEN_LOOP || ((loop == DJI_MOTOR_CURRENT_LOOP || loop == DJI_MOTOR_SPEED_LOOP ||
                                            loop == DJI_MOTOR_ANGLE_LOOP) &&
                                           (enabled_loops & loop) != 0);
}

/** @brief 返回未指定减速比时采用的转子侧 / 输出侧传动比。 */
static float DJI_Motor_Get_Default_Gear_Ratio(Enum_DJIMotor_Type type)
{
    if (type == DJI_MOTOR_TYPE_M2006)
    {
        return 36.0f;
    }
    if (type == DJI_MOTOR_TYPE_M3508)
    {
        return 19.0f;
    }
    return 1.0f;
}

/**
 * @brief 根据型号、控制模式和电机 ID 解析收发 ID、帧内槽位及指令限幅。
 * @note command_limit 是协议原始指令范围，不是安培或伏特；GM6020 两种模式使用不同发送 ID。
 */
static bool DJI_Motor_Resolve_Protocol(Enum_DJIMotor_Type type, Enum_DJIMotor_Control_Mode mode,
                                       uint8_t can_id, uint32_t *rx_id, uint32_t *tx_id, uint8_t *slot,
                                       float *command_limit)
{
    if (can_id < 1 || can_id > 8 || (type == DJI_MOTOR_TYPE_GM6020 && can_id > 7) ||
        (type != DJI_MOTOR_TYPE_GM6020 && mode != DJI_MOTOR_CONTROL_CURRENT))
    {
        return false;
    }

    /** 每帧容纳四台电机，ID 1~4、5~8 分别映射到各自报文的槽位 0~3。 */
    *slot = (can_id - 1) % 4;
    if (type == DJI_MOTOR_TYPE_GM6020)
    {
        *rx_id = 0x204 + can_id;
        if (mode == DJI_MOTOR_CONTROL_VOLTAGE)
        {
            *tx_id = can_id <= 4 ? 0x1FF : 0x2FF;
            *command_limit = 25000.0f;
        }
        else
        {
            *tx_id = can_id <= 4 ? 0x1FE : 0x2FE;
            *command_limit = 16384.0f;
        }
    }
    else
    {
        *rx_id = 0x200 + can_id;
        *tx_id = can_id <= 4 ? 0x200 : 0x1FF;
        *command_limit = type == DJI_MOTOR_TYPE_M2006 ? 10000.0f : 16384.0f;
    }
    return true;
}

/** @brief 优先复用同一 (总线, 发送 ID) 的物理组，否则返回空闲位置；无空位返回 -1。 */
static int DJI_Motor_Find_Group(FDCAN_HandleTypeDef *hfdcan, uint32_t tx_id)
{
    for (uint8_t i = 0; i < DJI_MOTOR_MAX_GROUPS; ++i)
    {
        if (DJI_Motor_Tx_Groups[i].initialized && DJI_Motor_Tx_Groups[i].message.hfdcan == hfdcan &&
            DJI_Motor_Tx_Groups[i].message.id == tx_id)
        {
            return i;
        }
    }
    for (uint8_t i = 0; i < DJI_MOTOR_MAX_GROUPS; ++i)
    {
        if (!DJI_Motor_Tx_Groups[i].initialized)
        {
            return i;
        }
    }
    return -1;
}

/** @brief 查找反馈注册空位；同一总线上的反馈 ID 已占用时拒绝重复注册。 */
static int DJI_Motor_Find_Free_Registration(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_id)
{
    int free_index = -1;
    for (uint8_t i = 0; i < DJI_MOTOR_MAX_MOTORS; ++i)
    {
        if (DJI_Motor_Registrations[i].used && DJI_Motor_Registrations[i].hfdcan == hfdcan &&
            DJI_Motor_Registrations[i].rx_id == rx_id)
        {
            return -1;
        }
        if (!DJI_Motor_Registrations[i].used && free_index < 0)
        {
            free_index = i;
        }
    }
    return free_index;
}

/**
 * @brief 校验控制配置，初始化 PID，并绑定反馈回调和发送槽位。
 * @return true 初始化完成；false 配置不合法、资源冲突或回调注册失败。
 * @note 应先初始化同一物理报文内的所有电机，再创建逻辑组；收到反馈前 Control 会保持零指令。
 */
bool DJIMotor_Init(Struct_DJIMotor *self, const Struct_DJIMotor_Init_Config *config)
{
    if (!self || !config || self->initialized || config->hfdcan == NULL || config->feedback_timeout_ms == 0 ||
        ((config->close_loop & DJI_MOTOR_CURRENT_LOOP) != 0 &&
         !DJI_Motor_Check_PID_Config(&config->current_pid)) ||
        ((config->close_loop & DJI_MOTOR_SPEED_LOOP) != 0 &&
         !DJI_Motor_Check_PID_Config(&config->speed_pid)) ||
        ((config->close_loop & DJI_MOTOR_ANGLE_LOOP) != 0 &&
         !DJI_Motor_Check_PID_Config(&config->angle_pid)) ||
        (config->close_loop & ~(DJI_MOTOR_CURRENT_LOOP | DJI_MOTOR_SPEED_LOOP | DJI_MOTOR_ANGLE_LOOP)) != 0 ||
        !DJI_Motor_Valid_Outer_Loop(config->outer_loop, config->close_loop) ||
        (config->angle_feedback == DJI_MOTOR_FEEDBACK_EXTERNAL && config->external_angle == NULL) ||
        (config->speed_feedback == DJI_MOTOR_FEEDBACK_EXTERNAL && config->external_speed == NULL))
    {
        return false;
    }

    uint32_t resolved_rx_id, tx_id;
    uint8_t resolved_slot;
    float resolved_limit;
    if (!DJI_Motor_Resolve_Protocol(config->motor_type, config->control_mode, config->can_id, &resolved_rx_id,
                                    &tx_id, &resolved_slot, &resolved_limit))
    {
        return false;
    }

    /** 物理组被逻辑组接管后不再接纳新电机，保证逻辑组覆盖该报文的全部已占用槽位。 */
    int group_index = DJI_Motor_Find_Group(config->hfdcan, tx_id);
    int registration_index = DJI_Motor_Find_Free_Registration(config->hfdcan, resolved_rx_id);
    if (group_index < 0 || registration_index < 0 ||
        (DJI_Motor_Tx_Groups[group_index].initialized &&
         (DJI_Motor_Tx_Groups[group_index].slot_owner[resolved_slot] != NULL ||
          DJI_Motor_Tx_Groups[group_index].send_owner != NULL)))
    {
        return false;
    }
    self->hfdcan = config->hfdcan;
    self->rx_id = resolved_rx_id;
    self->group = (uint8_t) group_index;
    self->slot = resolved_slot;
    self->close_loop = config->close_loop;
    self->outer_loop = config->outer_loop;
    self->angle_feedback = config->angle_feedback;
    self->speed_feedback = config->speed_feedback;
    self->external_angle = config->external_angle;
    self->external_speed = config->external_speed;
    self->current_feedforward = config->current_feedforward;
    self->speed_feedforward = config->speed_feedforward;
    self->reverse = config->reverse;
    self->command_limit = resolved_limit;
    self->gear_ratio = config->gear_ratio > 0.0f && !Basic_Math_Is_Invalid_Float(config->gear_ratio)
                           ? config->gear_ratio
                           : DJI_Motor_Get_Default_Gear_Ratio(config->motor_type);
    self->feedback_timeout_us = (uint64_t) config->feedback_timeout_ms * 1000;
    self->has_temperature = config->motor_type != DJI_MOTOR_TYPE_M2006;
    PID_Init(&self->current_pid, &config->current_pid);
    PID_Init(&self->speed_pid, &config->speed_pid);
    PID_Init(&self->angle_pid, &config->angle_pid);

    if (!Sys_Health_Register_Motor(DJIMotor_Health_Probe, self))
    {
        return false;
    }
    if (!BSP_CAN_RegisterCallback(resolved_rx_id, config->hfdcan, DJIMotor_CAN_RxCpltCallback, self))
    {
        Sys_Health_Unregister_Motor(DJIMotor_Health_Probe, self);
        return false;
    }

    /** 回调注册成功后再提交槽位归属，避免注册失败却占用全局分组资源。 */
    Struct_DJIMotor_Tx_Group *sender = &DJI_Motor_Tx_Groups[group_index];
    if (!sender->initialized)
    {
        sender->message.hfdcan = config->hfdcan;
        sender->message.id = tx_id;
        sender->message.len = 8;
        sender->initialized = true;
    }
    sender->slot_owner[resolved_slot] = self;
    DJI_Motor_Registrations[registration_index].hfdcan = config->hfdcan;
    DJI_Motor_Registrations[registration_index].rx_id = resolved_rx_id;
    DJI_Motor_Registrations[registration_index].used = true;
    const uint32_t primask = SYS_Enter_Critical();
    self->enabled = true;
    self->initialized = true;
    SYS_Exit_Critical(primask);
    return true;
}

/** @brief 供健康模块轮询单台实例；不触发超时处理、不修改使能或指令。 @author zzm */
static bool DJIMotor_Health_Probe(void *context, Struct_Sys_Health_Motor_Sample *sample)
{
    const Struct_DJIMotor *motor = (const Struct_DJIMotor *) context;
    if (motor == NULL || sample == NULL)
    {
        return false;
    }
    const uint32_t primask = SYS_Enter_Critical();
    const bool ready = motor->initialized;
    if (ready)
    {
        sample->Name = "DJI";
        sample->Bus = motor->hfdcan;
        sample->Feedback_Id = motor->rx_id;
        sample->Last_Feedback_us = motor->last_feedback_timestamp_us;
        sample->Feedback_Timeout_us = motor->feedback_timeout_us;
        sample->Feedback_Received = motor->feedback_initialized;
        sample->Enabled = motor->enabled;
        sample->Drive_Fault = false;
    }
    SYS_Exit_Critical(primask);
    return ready;
}

/**
 * @brief 保存控制目标，实际计算由 Control 执行。
 * @param ref 使用电机反馈时，角度目标为输出侧累计角度 rad，速度目标为输出侧 rad/s；
 *            电流环目标为协议电流原始值，无闭环时为协议指令值。
 * @note 使用外部反馈时，目标、反馈、前馈及 PID 参数需采用一致的单位和正方向。
 */
void DJIMotor_SetRef(Struct_DJIMotor *self, float ref)
{
    self->reference = ref;
}

/**
 * @brief 保存角度制目标：角度为 deg，速度为 deg/s，内部统一转换为弧度制。
 * @note 无条件执行单位转换；开环协议指令和电流目标应使用 SetRef。
 */
void DJIMotor_SetRef_Degree(Struct_DJIMotor *self, float ref)
{
    self->reference = ref / DJI_MOTOR_RADIAN_TO_DEGREE;
}

/** @brief 恢复本地使能标志，保留目标值；后续 Control 仍需有效反馈。 */
void DJIMotor_Enable(Struct_DJIMotor *self)
{
    self->enabled = true;
}

/**
 * @brief 切换到开环入口或已配置的单个控制环，保留目标值和 PID 状态。
 * @note 不转换已有目标的单位；切换后应按新入口重新设置目标。
 */
void DJIMotor_Set_Outer_Loop(Struct_DJIMotor *self, Enum_DJIMotor_Loop loop)
{
    if (DJI_Motor_Valid_Outer_Loop(loop, self->close_loop))
    {
        self->outer_loop = loop;
    }
}

/** @brief 在临界区内读取 64 位时间戳，防止 32 位 MCU 读取一半时被接收中断更新。 */
uint64_t DJIMotor_Get_Last_Feedback_Timestamp_Us(const Struct_DJIMotor *self)
{
    uint32_t interrupt_state = SYS_Enter_Critical();
    uint64_t timestamp_us = self->last_feedback_timestamp_us;
    SYS_Exit_Critical(interrupt_state);
    return timestamp_us;
}

/**
 * @brief 在 CAN 接收中断中解码反馈，更新连续角度、滤波速度和在线时间戳。
 * @note 累计角度以首帧的编码器绝对位置为起点，首帧不会自动归零。
 */
static void DJIMotor_CAN_RxCpltCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t *data, uint32_t len,
                                        void *context)
{
    Struct_DJIMotor *motor = (Struct_DJIMotor *) context;
    if (motor == NULL || data == NULL || len != 8 || hfdcan != motor->hfdcan || id != motor->rx_id)
    {
        return;
    }

    /** 反馈的编码器、转速和电流均为高字节在前；转速与电流按有符号 16 位数解释。 */
    uint16_t new_encoder = ((uint16_t) data[0] << 8) | data[1];
    if (new_encoder >= 8192)
    {
        return;
    }
    if (!motor->feedback_initialized)
    {
        motor->feedback_initialized = true;
    }
    else
    {
        /** 超过半圈的跳变视为跨越 0/8191 边界，要求相邻有效反馈间实际转动小于半圈。 */
        int32_t delta = (int32_t) new_encoder - motor->last_encoder;
        if (delta > 4096)
        {
            --motor->total_round;
        }
        else if (delta < -4096)
        {
            ++motor->total_round;
        }
    }
    motor->last_encoder = new_encoder;

    float direction = motor->reverse ? -1.0f : 1.0f;
    int16_t rpm = (int16_t) (((uint16_t) data[2] << 8) | data[3]);
    motor->feedback.encoder = new_encoder;
    motor->feedback.rotor_angle = direction * new_encoder * DJI_MOTOR_ENCODER_TO_RADIAN;
    motor->feedback.rotor_total_angle =
        direction * (motor->total_round * 2.0f * DJI_MOTOR_PI + new_encoder * DJI_MOTOR_ENCODER_TO_RADIAN);
    float measured_speed = direction * rpm * DJI_MOTOR_RPM_TO_RADIAN_PER_SECOND;
    motor->feedback.rotor_speed = DJI_MOTOR_ROTOR_SPEED_LPF_ALPHA * motor->feedback.rotor_speed +
                                  (1.0f - DJI_MOTOR_ROTOR_SPEED_LPF_ALPHA) * measured_speed;
    /** 角度和速度先统一逻辑方向，再通过减速比折算到输出轴；原始电流保留报文符号。 */
    motor->feedback.output_angle = motor->feedback.rotor_angle / motor->gear_ratio;
    motor->feedback.output_total_angle = motor->feedback.rotor_total_angle / motor->gear_ratio;
    motor->feedback.output_speed = motor->feedback.rotor_speed / motor->gear_ratio;
    motor->feedback.rotor_angle_degree = motor->feedback.rotor_angle * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.rotor_total_angle_degree = motor->feedback.rotor_total_angle * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.rotor_speed_degree_per_second = motor->feedback.rotor_speed * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.output_angle_degree = motor->feedback.output_angle * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.output_total_angle_degree =
        motor->feedback.output_total_angle * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.output_speed_degree_per_second =
        motor->feedback.output_speed * DJI_MOTOR_RADIAN_TO_DEGREE;
    motor->feedback.current_raw = (int16_t) (((uint16_t) data[4] << 8) | data[5]);
    if (motor->has_temperature)
    {
        motor->feedback.temperature = data[6];
    }
    uint32_t interrupt_state = SYS_Enter_Critical();
    motor->last_feedback_timestamp_us = SYS_Timestamp_Get_Microsecond();
    motor->online = true;
    SYS_Exit_Critical(interrupt_state);
}

/** @brief 清零本电机的两个报文字节，保留同帧其他电机指令。 */
static void DJIMotor_Clear_Command(Struct_DJIMotor *self)
{
    if (!self->initialized)
    {
        return;
    }
    Struct_DJIMotor_Tx_Group *sender = &DJI_Motor_Tx_Groups[self->group];
    sender->message.data[2 * self->slot] = 0;
    sender->message.data[2 * self->slot + 1] = 0;
}

/**
 * @brief 检查电机是否已使能且反馈未超时；未就绪时清零指令与各环积分。
 * @note online 由有效反馈置位，超时后收到新反馈即可恢复；此处只修改本地报文缓冲。
 */
static bool DJIMotor_Check_Feedback_Timeout(Struct_DJIMotor *self)
{
    if (!self->initialized)
    {
        return false;
    }

    uint32_t interrupt_state = SYS_Enter_Critical();
    uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    if (self->online && now_us - self->last_feedback_timestamp_us > self->feedback_timeout_us)
    {
        self->online = false;
    }
    bool ready = self->enabled && self->online;
    SYS_Exit_Critical(interrupt_state);
    if (ready)
    {
        return true;
    }

    DJIMotor_Clear_Command(self);
    PID_Set_Integral_Error(&self->current_pid, 0.0f);
    PID_Set_Integral_Error(&self->speed_pid, 0.0f);
    PID_Set_Integral_Error(&self->angle_pid, 0.0f);
    return false;
}

/**
 * @brief 执行配置允许的串级 PID，将最终指令写入本电机的物理槽位。
 * @note 调用周期应与 PID 的 D_T 一致；本函数只组帧，随后由逻辑组 Send 发布到 CAN 周期槽。
 */
void DJIMotor_Control(Struct_DJIMotor *self)
{
    if (!self->initialized)
    {
        return;
    }
    if (!DJIMotor_Check_Feedback_Timeout(self))
    {
        return;
    }

    /** output 逐级传递：角度环输出作为速度目标，速度环输出作为电流目标或最终协议指令。 */
    float output = self->reference;
    if ((self->close_loop & DJI_MOTOR_ANGLE_LOOP) != 0 && self->outer_loop == DJI_MOTOR_ANGLE_LOOP)
    {
        PID_Set_Target(&self->angle_pid, output);
        PID_Set_Now(&self->angle_pid, self->angle_feedback == DJI_MOTOR_FEEDBACK_EXTERNAL
                                          ? *self->external_angle
                                          : self->feedback.output_total_angle);
        PID_TIM_Calculate_PeriodElapsedCallback(&self->angle_pid);
        output = PID_Get_Out(&self->angle_pid);
    }
    if ((self->close_loop & DJI_MOTOR_SPEED_LOOP) != 0 &&
        (self->outer_loop == DJI_MOTOR_ANGLE_LOOP || self->outer_loop == DJI_MOTOR_SPEED_LOOP))
    {
        /** 速度前馈加在速度环目标侧，只有本次实际执行速度环时才参与计算。 */
        if (self->speed_feedforward != NULL)
        {
            output += *self->speed_feedforward;
        }
        PID_Set_Target(&self->speed_pid, output);
        PID_Set_Now(&self->speed_pid, self->speed_feedback == DJI_MOTOR_FEEDBACK_EXTERNAL
                                          ? *self->external_speed
                                          : self->feedback.output_speed);
        PID_TIM_Calculate_PeriodElapsedCallback(&self->speed_pid);
        output = PID_Get_Out(&self->speed_pid);
    }
    /** 电流前馈在电流环之前叠加；未启用电流环时直接叠加到最终协议指令。 */
    if (self->current_feedforward != NULL)
    {
        output += *self->current_feedforward;
    }
    /** 电流环只由 close_loop 决定是否执行，不受 outer_loop 对角度环、速度环的选择影响。 */
    if ((self->close_loop & DJI_MOTOR_CURRENT_LOOP) != 0)
    {
        float logical_current = self->reverse ? -self->feedback.current_raw : self->feedback.current_raw;
        PID_Set_Target(&self->current_pid, output);
        PID_Set_Now(&self->current_pid, logical_current);
        PID_TIM_Calculate_PeriodElapsedCallback(&self->current_pid);
        output = PID_Get_Out(&self->current_pid);
    }
    if (self->reverse)
    {
        output = -output;
    }
    if (Basic_Math_Is_Invalid_Float(output))
    {
        output = 0.0f;
    }
    Basic_Math_Constrain_Ptr_f32(&output, -self->command_limit, self->command_limit);

    /** 将逻辑输出恢复为电机方向并限幅后，以有符号 16 位补码、高字节在前写入共享报文。 */
    int16_t command = (int16_t) output;
    uint16_t raw = (uint16_t) command;
    Struct_DJIMotor_Tx_Group *sender = &DJI_Motor_Tx_Groups[self->group];
    sender->message.data[2 * self->slot] = (uint8_t) ((raw >> 8) & 0xFF);
    sender->message.data[2 * self->slot + 1] = (uint8_t) (raw & 0xFF);
    self->command_timestamp_us = SYS_Timestamp_Get_Microsecond();
}

/** @brief 检查共享帧各电机的反馈和指令龄期后再发布。 */
static bool DJIMotor_Publish_Group(Struct_DJIMotor *self)
{
    Struct_DJIMotor_Tx_Group *sender = &DJI_Motor_Tx_Groups[self->group];
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    uint64_t oldest_command_us = now_us;
    for (uint8_t i = 0; i < 4; i++)
    {
        Struct_DJIMotor *motor = sender->slot_owner[i];
        if (motor == NULL || !DJIMotor_Check_Feedback_Timeout(motor))
        {
            continue;
        }
        const uint64_t command_us = motor->command_timestamp_us;
        if (now_us - command_us > CAN_TX_SLOT_MAX_AGE_US)
        {
            DJIMotor_Clear_Command(motor);
        }
        else if (command_us < oldest_command_us &&
                 (sender->message.data[2 * i] != 0U || sender->message.data[2 * i + 1] != 0U))
        {
            oldest_command_us = command_us;
        }
    }
    const uint8_t stop_data[FDCAN_MAX_PAYLOAD] = {0};
    if (memcmp(sender->message.data, stop_data, sizeof(stop_data)) == 0)
    {
        return CAN_Tx_PerformSafe(&sender->message);
    }
    return CAN_Tx_PerformStamped(&sender->message, oldest_command_us);
}

/**
 * @brief 失能本电机并发布整组报文，仅保留其他电机的新鲜指令。
 * @return true 表示周期发送缓冲已更新，实际停机状态以反馈帧为准。
 */
bool DJIMotor_Disable(Struct_DJIMotor *self)
{
    self->enabled = false;
    if (!self->initialized)
    {
        return false;
    }
    DJIMotor_Clear_Command(self);
    const Struct_CAN_Tx_Msg *message = &DJI_Motor_Tx_Groups[self->group].message;
    BSP_CAN_DiscardPendingSlot(message->hfdcan, message->id);
    return DJIMotor_Publish_Group(self);
}

/**
 * @brief 切换角度环或速度环的反馈来源，外部反馈只保存指针并在 Control 时读取。
 * @note 调用者须保证外部变量在使用期间有效，单位、正方向与相应目标一致。
 */
bool DJIMotor_Set_Feedback_Source(Struct_DJIMotor *self, Enum_DJIMotor_Loop loop,
                                  Enum_DJIMotor_Feedback source, const float *external_value)
{
    if (source == DJI_MOTOR_FEEDBACK_EXTERNAL && external_value == NULL)
    {
        return false;
    }
    if (loop == DJI_MOTOR_ANGLE_LOOP)
    {
        self->angle_feedback = source;
        self->external_angle = external_value;
        return true;
    }
    if (loop == DJI_MOTOR_SPEED_LOOP)
    {
        self->speed_feedback = source;
        self->external_speed = external_value;
        return true;
    }
    return false;
}

/**
 * @brief 将同一物理发送报文中的电机绑定为逻辑组。
 * @note 参数须从 motor1 起连续非空、互不重复，并包含该物理组内全部已注册电机。
 *       参数顺序决定 SetRef 的目标对应关系，报文字节位置仍由各电机 ID 决定。
 */
bool DJIMotor_Group_Init(Struct_DJIMotor_Group *self, Struct_DJIMotor *motor1, Struct_DJIMotor *motor2,
                         Struct_DJIMotor *motor3, Struct_DJIMotor *motor4)
{
    Struct_DJIMotor *new_motors[4] = {motor1, motor2, motor3, motor4};
    if (self->initialized || motor1 == NULL)
    {
        return false;
    }

    uint8_t count = 0;
    bool found_null = false;
    uint8_t target_group = motor1->group;
    for (uint8_t i = 0; i < 4; ++i)
    {
        if (new_motors[i] == NULL)
        {
            found_null = true;
            continue;
        }
        if (found_null)
        {
            return false;
        }
        if (!new_motors[i]->initialized || new_motors[i]->group != target_group)
        {
            return false;
        }
        for (uint8_t j = 0; j < i; ++j)
        {
            if (new_motors[j] == new_motors[i])
            {
                return false;
            }
        }
        ++count;
    }

    Struct_DJIMotor_Tx_Group *sender = &DJI_Motor_Tx_Groups[target_group];
    if (sender->send_owner != NULL)
    {
        return false;
    }
    for (uint8_t slot = 0; slot < 4; ++slot)
    {
        if (sender->slot_owner[slot] == NULL)
        {
            continue;
        }
        bool included = false;
        for (uint8_t i = 0; i < count; ++i)
        {
            if (new_motors[i] == sender->slot_owner[slot])
            {
                included = true;
            }
        }
        if (!included)
        {
            return false;
        }
    }

    for (uint8_t i = 0; i < 4; ++i)
    {
        self->motors[i] = new_motors[i];
    }
    self->motor_count = count;
    self->physical_group = target_group;
    sender->send_owner = self;
    self->initialized = true;
    return true;
}

/** @brief 按 Init 的成员顺序保存目标，单位与单电机 SetRef 相同，不计算或发送。 */
void DJIMotor_Group_SetRef(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3, float ref4)
{
    if (!self->initialized)
    {
        return;
    }
    float targets[4] = {ref1, ref2, ref3, ref4};
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        DJIMotor_SetRef(self->motors[i], targets[i]);
    }
}

/** @brief 按成员顺序保存 deg 或 deg/s 目标，仅用于各成员的角度或速度入口。 */
void DJIMotor_Group_SetRef_Degree(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3, float ref4)
{
    if (!self->initialized)
    {
        return;
    }
    const float refs[4] = {ref1, ref2, ref3, ref4};
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        DJIMotor_SetRef_Degree(self->motors[i], refs[i]);
    }
}

/** @brief 批量设置目标并计算各电机指令，需另行调用 Send 发布组报文。 */
void DJIMotor_Group_Update(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3, float ref4)
{
    DJIMotor_Group_SetRef(self, ref1, ref2, ref3, ref4);
    DJIMotor_Group_Control(self);
}

/** @brief 使用已保存的目标计算组内各电机指令，需另行调用 Send 发布报文。 */
void DJIMotor_Group_Control(Struct_DJIMotor_Group *self)
{
    if (!self->initialized)
    {
        return;
    }
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        DJIMotor_Control(self->motors[i]);
    }
}

/**
 * @brief 设置目标、执行控制并发布组报文。
 * @return true 发布成功且组内电机均在线、使能；存在未就绪电机时仍会发布含零指令的报文。
 */
bool DJIMotor_Group_Control_With_Ref(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3,
                                     float ref4)
{
    if (!self->initialized)
    {
        return false;
    }
    DJIMotor_Group_SetRef(self, ref1, ref2, ref3, ref4);
    DJIMotor_Group_Control(self);
    bool ready = true;
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        if (!self->motors[i]->online || !self->motors[i]->enabled)
        {
            ready = false;
        }
    }
    return DJIMotor_Group_Send(self) && ready;
}

/**
 * @brief 设置角度制目标、执行控制并发布组报文。
 * @return true 表示报文已发布且全部成员在线使能；false 表示发布失败或存在未就绪成员（在线成员仍会发布）。
 * @note 目标转换规则与 SetRef_Degree 相同；实际执行以反馈帧为准。
 */
bool DJIMotor_Group_Control_Degree(Struct_DJIMotor_Group *self, float ref1, float ref2, float ref3,
                                   float ref4)
{
    if (!self->initialized)
    {
        return false;
    }
    DJIMotor_Group_SetRef_Degree(self, ref1, ref2, ref3, ref4);
    DJIMotor_Group_Control(self);
    bool ready = true;
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        if (!self->motors[i]->online || !self->motors[i]->enabled)
        {
            ready = false;
        }
    }
    return DJIMotor_Group_Send(self) && ready;
}

/**
 * @brief 发布整组最新报文，发布前再次检查反馈超时，避免沿用离线电机的旧指令。
 * @return true 已更新 BSP 周期发送槽；实际 CAN 发送由发送任务完成。
 */
bool DJIMotor_Group_Send(Struct_DJIMotor_Group *self)
{
    if (!self->initialized)
    {
        return false;
    }
    return DJIMotor_Publish_Group(self->motors[0]);
}

/** @brief 恢复组内各电机的本地使能标志，后续控制沿用已保存的目标。 */
void DJIMotor_Group_Enable(Struct_DJIMotor_Group *self)
{
    if (!self->initialized)
    {
        return;
    }
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        DJIMotor_Enable(self->motors[i]);
    }
}

/** @brief 清零组内全部电机指令后统一发布，避免逐台失能时发布中间状态。 */
bool DJIMotor_Group_Disable(Struct_DJIMotor_Group *self)
{
    if (!self->initialized)
    {
        return false;
    }
    for (uint8_t i = 0; i < self->motor_count; ++i)
    {
        self->motors[i]->enabled = false;
        DJIMotor_Clear_Command(self->motors[i]);
    }
    const Struct_CAN_Tx_Msg *message = &DJI_Motor_Tx_Groups[self->physical_group].message;
    BSP_CAN_DiscardPendingSlot(message->hfdcan, message->id);
    return DJIMotor_Group_Send(self);
}
