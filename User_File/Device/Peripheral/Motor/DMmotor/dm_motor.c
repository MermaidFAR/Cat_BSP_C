/**
 * @file dm_motor.c
 * @brief 达妙电机控制帧编码、反馈解析与模式切换。
 * @author Kylin-6
 * @note 原始驱动由 Kylin-6 在 PR #4 贡献，后续适配由 zzm 维护。
 */

/* Includes ------------------------------------------------------------------*/

#include "dm_motor.h"
#include "alg_basic.h"
#include "sys_critical.h"
#include "sys_health.h"
#include "sys_timestamp.h"

#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/** 控制模式通过 CAN ID 偏移区分；参数读写使用独立的 0x7FF 标准帧。 */
static const uint32_t DM_SPEED_MODE_ID_OFFSET = 0x200U;
static const uint32_t DM_POSITION_SPEED_MODE_ID_OFFSET = 0x100U;
static const uint32_t DM_FORCE_POSITION_MODE_ID_OFFSET = 0x300U;
static const uint32_t DM_PARAMETER_ID = 0x7FFU;
static const uint64_t DM_MODE_TIMEOUT_US = 250000; ///< 模式切换应答等待上限，单位 us。
static const uint8_t DM_CMD_ENABLE = 0xFCU;
static const uint8_t DM_CMD_DISABLE = 0xFDU;
static const uint8_t DM_CMD_ZERO_POSITION = 0xFEU;
static const uint8_t DM_CMD_CLEAR_ERROR = 0xFBU;
static const float DM_KP_MIN = 0.0f;
static const float DM_KP_MAX = 500.0f;
static const float DM_KD_MIN = 0.0f;
static const float DM_KD_MAX = 5.0f;
static const uint8_t DM_FEEDBACK_ENABLED = 1;

/* Private function declarations ---------------------------------------------*/

static void DMMotor_FeedbackCallback(FDCAN_HandleTypeDef *callback_hfdcan, uint32_t id, uint8_t *data,
                                     uint32_t len, void *context);
static bool DMMotor_SendModeCommand(Struct_DMMotor *self, uint8_t command);
static bool DMMotor_Health_Probe(void *context, Struct_Sys_Health_Motor_Sample *sample);
static uint32_t DMMotor_ControlId(const Struct_DMMotor *self);
static void DMMotor_DiscardMotion(Struct_DMMotor *self);

void DMMotor_Default_Config(Struct_DMMotor_Init_Config *cfg)
{
    *cfg = (Struct_DMMotor_Init_Config){.mode = DM_MODE_MIT,
                                        .position_max = 12.5f,
                                        .velocity_max = 30.0f,
                                        .torque_max = 10.0f,
                                        .feedback_timeout_ms = DM_MOTOR_DEFAULT_FEEDBACK_TIMEOUT_MS};
}

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 在 CAN 接收中断中处理模式写入应答或运动反馈。
 * @note master_id 是主控接收 ID，数据首字节低 4 位还需匹配电机 can_id。
 */
static void DMMotor_FeedbackCallback(FDCAN_HandleTypeDef *callback_hfdcan, uint32_t id, uint8_t *data,
                                     uint32_t len, void *context)
{
    Struct_DMMotor *motor = (Struct_DMMotor *) context;
    if (len < 8U || motor->hfdcan != callback_hfdcan || motor->master_id != id ||
        (data[0] & 0x0FU) != motor->can_id)
    {
        return;
    }

    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    if (motor->mode_pending && now_us - motor->mode_request_timestamp_us >= DM_MODE_TIMEOUT_US)
    {
        motor->mode_pending = false;
    }

    /** 参数应答与运动反馈共用接收入口，先识别 0x55 写入操作和 0x0A 模式参数。 */
    if (motor->requested_mode != 0 && data[0] == motor->can_id && data[1] == 0 && data[2] == 0x55 &&
        data[3] == 0x0A)
    {
        uint32_t returned_mode;
        memcpy(&returned_mode, &data[4], sizeof(returned_mode));
        if (returned_mode >= 1 && returned_mode <= 4)
        {
            /** 只有未超时且值匹配的应答才更新本地模式；合法的旧应答直接丢弃。 */
            if (motor->mode_pending && returned_mode == motor->requested_mode)
            {
                if (motor->mode_submission == DM_MODE_SUB_NEW_REQUEST)
                {
                    motor->mode_submission = DM_MODE_SUB_CONFIRMED;
                }
                else
                {
                    motor->mode = (Enum_DMMotor_Mode) returned_mode;
                }
                motor->mode_pending = false;
            }
        }
        // 已识别为模式参数应答，直接返回，跳过运动反馈解码。
        return;
    }

    /** 运动反馈布局：状态/ID 各 4 位，位置 16 位，速度与转矩各 12 位，末尾为两路温度。 */
    const float decoded_position = Basic_Math_Int_To_Float((data[1] << 8) | data[2], 0, 0xFFFF,
                                                           -motor->position_max, motor->position_max);
    const float direction = motor->reverse ? -1.0f : 1.0f;

    /**
     * 按位置协议量程展开连续位置：跨界周期为 2 * position_max，不是固定的 2π。
     * 相邻有效反馈间的真实位移需小于 position_max；首帧保留电机上报位置，不自动归零。
     */
    if (!motor->feedback_initialized)
    {
        motor->last_position = decoded_position;
        motor->feedback_initialized = true;
    }
    else if (decoded_position - motor->last_position > motor->position_max)
    {
        --motor->total_round;
    }
    else if (decoded_position - motor->last_position < -motor->position_max)
    {
        ++motor->total_round;
    }

    /** 先在电机原始方向上判断跨界，再统一位置、速度和转矩的逻辑正方向。 */
    motor->last_position = decoded_position;
    motor->feedback.position = direction * decoded_position;
    motor->feedback.total_position =
        direction * (decoded_position + motor->total_round * 2.0f * motor->position_max);
    motor->feedback.velocity = direction * Basic_Math_Int_To_Float((data[3] << 4) | (data[4] >> 4), 0, 0xFFF,
                                                                   -motor->velocity_max, motor->velocity_max);
    motor->feedback.torque = direction * Basic_Math_Int_To_Float(((data[4] & 0x0FU) << 8) | data[5], 0, 0xFFF,
                                                                 -motor->torque_max, motor->torque_max);
    motor->feedback.mos_temperature = data[6];
    motor->feedback.rotor_temperature = data[7];

    const uint32_t primask = SYS_Enter_Critical();
    motor->feedback.state = data[0] >> 4;
    motor->last_feedback_timestamp_us = now_us;
    motor->feedback_received = true;
    SYS_Exit_Critical(primask);
}

/**
 * @brief 发送使能、失能、清错或置零命令：前 7 字节固定为 0xFF，末字节为命令码。
 * @return true 表示命令已入队，执行状态以反馈帧为准。
 */
static bool DMMotor_SendModeCommand(Struct_DMMotor *self, uint8_t command)
{
    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = DMMotor_ControlId(self);
    message.len = 8U;
    memset(message.data, 0xFF, 7U);
    message.data[7] = command;
    return command == DM_CMD_ENABLE ? CAN_Tx_SubmitMotion(&message) : CAN_Tx_Submit(&message);
}

/**
 * @brief 保存通信和量程配置，注册以 master_id 为接收 ID 的反馈回调。
 * @note position_max、velocity_max、torque_max 分别为 rad、rad/s、N*m 的正向量程，
 *       必须与电机端配置一致；motor_mode 只设置本地初始模式，不会向电机发送切换命令。
 * @return true 回调注册成功；false 参数非法或接收 ID 注册失败。
 */
bool DMMotor_Init(Struct_DMMotor *self, const Struct_DMMotor_Init_Config *config)
{
    if (!self || !config || self->hfdcan != NULL || config->hfdcan == NULL || config->can_id > 0x0F ||
        config->master_id > 0x7FF || config->feedback_timeout_ms == 0 || config->mode < DM_MODE_MIT ||
        config->mode > DM_MODE_FORCE_POSITION)
    {
        return false;
    }

    if (Basic_Math_Is_Invalid_Float(config->position_max) || config->position_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(config->velocity_max) || config->velocity_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(config->torque_max) || config->torque_max <= 0.0f)
    {
        return false;
    }

    const uint32_t primask = SYS_Enter_Critical();
    if (!Sys_Health_Register_Motor(DMMotor_Health_Probe, self))
    {
        SYS_Exit_Critical(primask);
        return false;
    }
    if (!BSP_CAN_RegisterCallback(config->master_id, config->hfdcan, DMMotor_FeedbackCallback, self))
    {
        Sys_Health_Unregister_Motor(DMMotor_Health_Probe, self);
        SYS_Exit_Critical(primask);
        return false;
    }
    self->hfdcan = config->hfdcan;
    self->can_id = config->can_id;
    self->master_id = config->master_id;
    self->mode = config->mode;
    self->reverse = config->reverse;
    self->position_max = config->position_max;
    self->velocity_max = config->velocity_max;
    self->torque_max = config->torque_max;
    self->feedback_timeout_us = (uint64_t) config->feedback_timeout_ms * 1000ULL;
    self->last_feedback_timestamp_us = 0;
    self->feedback_received = false;
    SYS_Exit_Critical(primask);
    return true;
}

static bool DMMotor_Health_Probe(void *context, Struct_Sys_Health_Motor_Sample *sample)
{
    const Struct_DMMotor *motor = (const Struct_DMMotor *) context;
    if (motor == NULL || sample == NULL)
    {
        return false;
    }

    const uint32_t primask = SYS_Enter_Critical();
    const bool ready = motor->hfdcan != NULL;
    if (ready)
    {
        sample->Name = "DM";
        sample->Bus = motor->hfdcan;
        sample->Feedback_Id = motor->master_id;
        sample->Last_Feedback_us = motor->last_feedback_timestamp_us;
        sample->Feedback_Timeout_us = motor->feedback_timeout_us;
        sample->Feedback_Received = motor->feedback_received;
        sample->Enabled = motor->feedback_received && motor->feedback.state == DM_FEEDBACK_ENABLED;
        // 达妙反馈状态 0 为失能，1 为使能，其余按驱动故障处理。
        sample->Drive_Fault = motor->feedback_received && motor->feedback.state > DM_FEEDBACK_ENABLED;
    }
    SYS_Exit_Critical(primask);
    return ready;
}

/** @brief 按本地记录的模式选择管理命令的发送 ID；切换待应答期间仍使用原模式。 */
static uint32_t DMMotor_ControlId(const Struct_DMMotor *self)
{
    switch (self->mode)
    {
    case DM_MODE_POSITION_SPEED:
        return DM_POSITION_SPEED_MODE_ID_OFFSET + self->can_id;
    case DM_MODE_SPEED:
        return DM_SPEED_MODE_ID_OFFSET + self->can_id;
    case DM_MODE_FORCE_POSITION:
        return DM_FORCE_POSITION_MODE_ID_OFFSET + self->can_id;
    case DM_MODE_MIT:
    default:
        return self->can_id;
    }
}

bool DMMotor_Enable(Struct_DMMotor *self)
{
    DMMotor_DiscardMotion(self);
    return DMMotor_SendModeCommand(self, DM_CMD_ENABLE);
}

bool DMMotor_Disable(Struct_DMMotor *self)
{
    DMMotor_DiscardMotion(self);
    return DMMotor_SendModeCommand(self, DM_CMD_DISABLE);
}

static void DMMotor_DiscardMotion(Struct_DMMotor *self)
{
    BSP_CAN_DiscardPendingSlot(self->hfdcan, self->can_id);
    BSP_CAN_DiscardPendingSlot(self->hfdcan, DM_POSITION_SPEED_MODE_ID_OFFSET + self->can_id);
    BSP_CAN_DiscardPendingSlot(self->hfdcan, DM_SPEED_MODE_ID_OFFSET + self->can_id);
    BSP_CAN_DiscardPendingSlot(self->hfdcan, DM_FORCE_POSITION_MODE_ID_OFFSET + self->can_id);
}

bool DMMotor_ClearError(Struct_DMMotor *self)
{
    return DMMotor_SendModeCommand(self, DM_CMD_CLEAR_ERROR);
}

/**
 * @brief 提交置零命令，入队成功后清除本地位置展开状态。
 * @note 入队失败保持本地状态；入队成功后下一帧反馈重建起点，置零结果以反馈为准。
 */
bool DMMotor_SetZeroPosition(Struct_DMMotor *self)
{
    if (!DMMotor_SendModeCommand(self, DM_CMD_ZERO_POSITION))
    {
        return false;
    }
    const uint32_t primask = SYS_Enter_Critical();
    self->feedback_initialized = false;
    self->last_position = 0.0f;
    self->total_round = 0;
    self->feedback.total_position = 0.0f;
    SYS_Exit_Critical(primask);
    return true;
}

/**
 * @brief 向 0x7FF 提交模式参数写入请求，由匹配应答确认后更新本地 mode。
 * @note 待应答期间允许重发同一模式且不延长原超时窗口；不同模式请求需等应答或超时后重试。
 */
bool DMMotor_SetMode(Struct_DMMotor *self, Enum_DMMotor_Mode new_mode)
{
    const uint32_t mode_value = (uint32_t) new_mode;
    if (mode_value < 1 || mode_value > 4)
    {
        return false;
    }

    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = DM_PARAMETER_ID;
    message.len = 8U;
    message.data[0] = self->can_id;
    message.data[1] = 0U;
    message.data[2] = 0x55U;
    message.data[3] = 0x0AU;
    /** 参数值占后 4 字节，沿用 STM32 的小端内存布局。 */
    memcpy(&message.data[4], &mode_value, sizeof(mode_value));
    // 先登记，再入队。发送任务可能在 CAN_Tx_Submit 返回前就发出命令。
    uint32_t primask = SYS_Enter_Critical();
    if (self->mode_submission != DM_MODE_SUB_IDLE)
    {
        SYS_Exit_Critical(primask);
        return false;
    }
    const uint64_t now_us = SYS_Timestamp_Get_Microsecond();
    if (self->mode_pending && now_us - self->mode_request_timestamp_us >= DM_MODE_TIMEOUT_US)
    {
        self->mode_pending = false;
    }
    if (self->mode_pending && self->requested_mode != mode_value)
    {
        SYS_Exit_Critical(primask);
        return false;
    }
    const bool new_request = !self->mode_pending;
    const uint32_t previous_request = self->requested_mode;
    if (new_request)
    {
        self->mode_request_timestamp_us = now_us;
        self->requested_mode = mode_value;
        self->mode_pending = true;
    }
    self->mode_submission = new_request ? DM_MODE_SUB_NEW_REQUEST : DM_MODE_SUB_RETRY;
    SYS_Exit_Critical(primask);

    const bool submitted = CAN_Tx_Submit(&message);

    primask = SYS_Enter_Critical();
    if (!submitted && new_request)
    {
        self->mode_pending = false;
        self->requested_mode = previous_request;
    }
    else if (self->mode_submission == DM_MODE_SUB_CONFIRMED)
    {
        self->mode = new_mode;
    }
    self->mode_submission = DM_MODE_SUB_IDLE;
    SYS_Exit_Critical(primask);
    return submitted;
}

/**
 * @brief 将 MIT 位置、速度、增益和转矩目标限幅、量化后打包为 8 字节控制帧。
 * @note 反向配置只改变位置、速度、转矩符号，kp/kd 保持非负；量程需与电机端一致。
 *       本函数直接发布 MIT 格式报文，调用者需保证电机已处于对应模式。
 */
void DMMotor_SetMIT(Struct_DMMotor *self, float position_rad, float velocity_rad_s, float kp, float kd,
                    float torque_nm)
{
    if (Basic_Math_Is_Invalid_Float(position_rad) || Basic_Math_Is_Invalid_Float(velocity_rad_s) ||
        Basic_Math_Is_Invalid_Float(kp) || Basic_Math_Is_Invalid_Float(kd) ||
        Basic_Math_Is_Invalid_Float(torque_nm))
    {
        return;
    }
    const float direction = self->reverse ? -1.0f : 1.0f;
    /** 位置量化为 16 位，速度、kp、kd、转矩各量化为 12 位，总计 64 位。 */
    const uint16_t position = (uint16_t) Basic_Math_Float_To_Int(
        Basic_Math_Constrain_f32(direction * position_rad, -self->position_max, self->position_max),
        -self->position_max, self->position_max, 0, 0xFFFF);
    const uint16_t velocity = (uint16_t) Basic_Math_Float_To_Int(
        Basic_Math_Constrain_f32(direction * velocity_rad_s, -self->velocity_max, self->velocity_max),
        -self->velocity_max, self->velocity_max, 0, 0xFFF);
    const uint16_t proportional = (uint16_t) Basic_Math_Float_To_Int(
        Basic_Math_Constrain_f32(kp, DM_KP_MIN, DM_KP_MAX), DM_KP_MIN, DM_KP_MAX, 0, 0xFFF);
    const uint16_t derivative = (uint16_t) Basic_Math_Float_To_Int(
        Basic_Math_Constrain_f32(kd, DM_KD_MIN, DM_KD_MAX), DM_KD_MIN, DM_KD_MAX, 0, 0xFFF);
    const uint16_t torque = (uint16_t) Basic_Math_Float_To_Int(
        Basic_Math_Constrain_f32(direction * torque_nm, -self->torque_max, self->torque_max),
        -self->torque_max, self->torque_max, 0, 0xFFF);

    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = self->can_id;
    message.len = 8U;
    /** 各字段高位在前；data[3] 拼接速度/kp，data[6] 拼接 kd/转矩的半字节。 */
    message.data[0] = (uint8_t) (position >> 8);
    message.data[1] = (uint8_t) position;
    message.data[2] = (uint8_t) (velocity >> 4);
    message.data[3] = (uint8_t) (((velocity & 0x0FU) << 4) | (proportional >> 8));
    message.data[4] = (uint8_t) proportional;
    message.data[5] = (uint8_t) (derivative >> 4);
    message.data[6] = (uint8_t) (((derivative & 0x0FU) << 4) | (torque >> 8));
    message.data[7] = (uint8_t) torque;
    CAN_Tx_Perform(&message);
}

/**
 * @brief 发布位置速度模式目标，前 4 字节为位置 rad，后 4 字节为非负速度限幅 rad/s。
 * @note 两个 float 直接按 STM32 小端内存布局复制，不经过 MIT 整数量化；
 *       位置随 reverse 翻转，速度限幅始终为非负幅值；不自动切换模式。
 */
void DMMotor_SetPositionSpeed(Struct_DMMotor *self, float position_rad, float velocity_rad_s)
{
    if (Basic_Math_Is_Invalid_Float(position_rad) || Basic_Math_Is_Invalid_Float(velocity_rad_s))
    {
        return;
    }

    const float direction = self->reverse ? -1.0f : 1.0f;
    position_rad *= direction;
    velocity_rad_s = Basic_Math_Abs_f32(velocity_rad_s);

    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = DM_POSITION_SPEED_MODE_ID_OFFSET + self->can_id;
    message.len = 8U;
    memcpy(&message.data[0], &position_rad, sizeof(position_rad));
    memcpy(&message.data[4], &velocity_rad_s, sizeof(velocity_rad_s));
    CAN_Tx_Perform(&message);
}

/** @brief 发布速度模式目标：4 字节小端 float，单位 rad/s；不自动切换模式。 */
void DMMotor_SetSpeed(Struct_DMMotor *self, float speed_rad_s)
{
    if (Basic_Math_Is_Invalid_Float(speed_rad_s))
    {
        return;
    }
    if (self->reverse)
    {
        speed_rad_s = -speed_rad_s;
    }

    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = DM_SPEED_MODE_ID_OFFSET + self->can_id;
    message.len = sizeof(speed_rad_s);
    memcpy(message.data, &speed_rad_s, sizeof(speed_rad_s));
    CAN_Tx_Perform(&message);
}

/**
 * @brief 发布力位模式目标：位置 float + 速度上限 uint16 + 电流比例上限 uint16，均为小端。
 * @param position_rad 目标位置，rad，随 reverse 改变符号。
 * @param velocity_limit_rad_s 速度幅值上限，限制在 0~100 rad/s 后按 0.01 rad/s 编码。
 * @param current_limit_ratio 电流上限比例，限制在 0~1 后编码为 0~10000。
 * @note 两个上限为非负幅值，不随方向翻转；本函数不自动切换模式。
 */
void DMMotor_SetForcePosition(Struct_DMMotor *self, float position_rad, float velocity_limit_rad_s,
                              float current_limit_ratio)
{
    if (Basic_Math_Is_Invalid_Float(position_rad) || Basic_Math_Is_Invalid_Float(velocity_limit_rad_s) ||
        Basic_Math_Is_Invalid_Float(current_limit_ratio))
    {
        return;
    }
    const float direction = self->reverse ? -1.0f : 1.0f;
    position_rad *= direction;
    const uint16_t velocity_limit =
        (uint16_t) (Basic_Math_Constrain_f32(velocity_limit_rad_s, 0.0f, 100.0f) * 100.0f);
    const uint16_t current_limit =
        (uint16_t) (Basic_Math_Constrain_f32(current_limit_ratio, 0.0f, 1.0f) * 10000.0f);

    Struct_CAN_Tx_Msg message = {0};
    message.hfdcan = self->hfdcan;
    message.id = DM_FORCE_POSITION_MODE_ID_OFFSET + self->can_id;
    message.len = 8U;
    memcpy(&message.data[0], &position_rad, sizeof(position_rad));
    message.data[4] = (uint8_t) velocity_limit;
    message.data[5] = (uint8_t) (velocity_limit >> 8);
    message.data[6] = (uint8_t) current_limit;
    message.data[7] = (uint8_t) (current_limit >> 8);
    CAN_Tx_Perform(&message);
}

/** @brief 复用 MIT 帧实现纯转矩目标：kp/kd 置零，仅保留转矩项，电机需处于 MIT 模式。 */
void DMMotor_SetTorque(Struct_DMMotor *self, float torque_nm)
{
    DMMotor_SetMIT(self, 0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}
