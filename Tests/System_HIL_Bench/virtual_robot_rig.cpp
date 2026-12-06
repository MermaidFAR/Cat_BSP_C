#include "virtual_robot_rig.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace
{
constexpr float dt = 0.001f;
constexpr float turn = 6.28318530718f;
constexpr float rpm_per_rad_s = 60.0f / turn;
constexpr float gear_ratio = 19.0f;

void require(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

void put_be(uint8_t *out, uint16_t bits)
{
    out[0] = static_cast<uint8_t>(bits >> 8);
    out[1] = static_cast<uint8_t>(bits);
}

void put_le(uint8_t *out, uint16_t bits)
{
    out[0] = static_cast<uint8_t>(bits);
    out[1] = static_cast<uint8_t>(bits >> 8);
}

int signed16(uint8_t hi, uint8_t lo)
{
    const int bits = hi * 256 + lo;
    return bits < 32768 ? bits : bits - 65536;
}

float wrap_turn(float radians)
{
    const float angle = std::fmod(radians, turn);
    return angle < 0.0f ? angle + turn : angle;
}

int pack_signed_range(float value, float bound, int max_code)
{
    const float bounded = std::clamp(value, -bound, bound);
    return static_cast<int>(std::lround((bounded + bound) * max_code / (2.0f * bound)));
}
}

bool VirtualRobotRig::init()
{
    BSP_CAN_ConfigInit();
    Sys_Health_Init();
    for (unsigned i = 0; i < dji.size(); ++i)
    {
        Struct_DJIMotor_Init_Config config{};
        DJIMotor_Default_Config(&config);
        config.hfdcan = &hfdcan1;
        config.can_id = i + 1;
        config.motor_type = DJI_MOTOR_TYPE_M3508;
        config.gear_ratio = gear_ratio;
        if (!DJIMotor_Init(&dji[i], &config))
            return false;
        // 速度环在功率限幅之前计算期望轴转矩，DJI 开环接口只接收换算后的电流协议值。
        PID_InitTypeDef speed_config;
        PID_Default_Config(&speed_config);
        speed_config.K_P = 0.45f;
        speed_config.Out_Max = 8.0f;
        speed_config.D_T = dt;
        PID_Init(&wheel_pid[i], &speed_config);
    }
    if (!DJIMotor_Group_Init(&group, &dji[0], &dji[1], &dji[2], &dji[3]))
        return false;
    for (unsigned i = 0; i < dm.size(); ++i)
    {
        Struct_DMMotor_Init_Config config;
        DMMotor_Default_Config(&config);
        config.hfdcan = &hfdcan2;
        config.can_id = i + 1;
        config.master_id = 0x11 + i;
        config.mode = DM_MODE_SPEED;
        if (!DMMotor_Init(&dm[i], &config))
            return false;
    }
    for (unsigned i = 0; i < qd.size(); ++i)
    {
        if (!QD4310_Init(&qd[i], i + 1, &hfdcan3))
            return false;
    }
    const PowerControlConfig_t config{4, static_power_w, baseline_friction, baseline_copper,
                                      0.0f, true, forgetting_factor, initial_covariance, 1.0f, 4.0f};
    if (!SpinMode_Init(&spin, nullptr) || !PowerControl_Init(&power, &config))
        return false;

    Sys_Health_Update();
    stop_drives();
    transfer();
    return true;
}

void VirtualRobotRig::stop_drives()
{
    BSP_CAN_SetMotionAllowed(false);
    BSP_CAN_DiscardPendingSlots();
    require(DJIMotor_Group_Disable(&group), "DJI 电机组未能提交零电流帧。");
    for (unsigned i = 0; i < dm.size(); ++i)
    {
        require(DMMotor_Disable(&dm[i]) && QD4310_Disable(&qd[i]), "伺服电机未能提交失能命令。");
    }
    wheel_target.fill(0.0f);
    power_input = {};
    power_output = {};
    running = false;
}

void VirtualRobotRig::step()
{
    hil_hal::advance_us(1000);
    ++step_count;
    // 本周期开始时，电机已执行上一周期真正送达的报文。先返回反馈，再巡检并生成新命令。
    sample_motors();
    if (health_updates && step_count % SYS_HEALTH_PERIOD_MS == 0)
        Sys_Health_Update();
    const bool safe = Sys_Health_Is_Safe();
    if (safe)
        update_control();
    else if (running)
        stop_drives();

    identification_accepted = false;
    if (safe && identification_enabled)
        update_identification();
    transfer();
}

void VirtualRobotRig::sample_motors()
{
    for (unsigned i = 0; i < shaft_speed.size(); ++i)
    {
        // DJI 的恒定轴转矩与线性阻尼形成一阶速度响应。两种伺服驱动以自己的速度指令闭环。
        const float previous = shaft_speed[i];
        float equilibrium;
        if (i < 4)
            equilibrium = 12.0f * wire_target[i];
        else if (i < 6)
            equilibrium = wire_target[i];
        else
            equilibrium = wire_target[i] / rpm_per_rad_s;
        shaft_speed[i] += (equilibrium - previous) * (dt / 0.080f);
        shaft_position[i] += shaft_speed[i] * dt;
        if (!feedback_enabled[i])
            continue;

        hil_hal::Frame frame{};
        frame.len = 8;
        uint8_t *data = frame.data.data();
        unsigned bus;
        if (i < 4)
        {
            bus = 1;
            frame.id = 0x201 + i;
            const int encoder = static_cast<int>(wrap_turn(shaft_position[i] * gear_ratio) * 8192.0f / turn) & 8191;
            put_be(data, encoder);
            put_be(data + 2, static_cast<int>(std::lround(shaft_speed[i] * gear_ratio * rpm_per_rad_s)));
            put_be(data + 4, static_cast<int>(std::lround(wire_target[i] * raw_per_nm)));
            data[6] = 35;
        }
        else if (i < 6)
        {
            bus = 2;
            frame.id = 0x11 + i - 4;
            data[0] = static_cast<uint8_t>((servo_enabled[i - 4] ? 0x10 : 0x00) | (i - 3));
            const float position = std::remainder(shaft_position[i], 25.0f);
            put_be(data + 1, pack_signed_range(position, 12.5f, 65535));
            const int velocity = pack_signed_range(shaft_speed[i], 30.0f, 4095);
            const int torque = pack_signed_range((shaft_speed[i] - previous) * 20.0f, 10.0f, 4095);
            data[3] = static_cast<uint8_t>(velocity >> 4);
            data[4] = static_cast<uint8_t>(((velocity & 15) << 4) | (torque >> 8));
            data[5] = static_cast<uint8_t>(torque);
            data[6] = 32;
            data[7] = 34;
        }
        else
        {
            bus = 3;
            frame.id = 0x501 + i - 6;
            data[0] = servo_enabled[i - 4] ? 1 : 0;
            const float amps = std::clamp((shaft_speed[i] - previous) * 10.0f, -10.0f, 10.0f);
            put_le(data + 2, static_cast<int>(std::lround(amps * 32767.0f / 10.0f)));
            put_le(data + 4, static_cast<int>(std::lround(shaft_speed[i] * rpm_per_rad_s * 32767.0f / 1000.0f)));
            put_le(data + 6, static_cast<int>(std::lround(wrap_turn(shaft_position[i]) * 65535.0f / turn)));
        }
        require(hil_hal::inject_rx(bus, frame), "虚拟接收邮箱未能递交电机反馈帧。");
    }
    for (unsigned i = 0; i < dji.size(); ++i)
    {
        sample_torque[i] = dji[i].feedback.current_raw / raw_per_nm;
        sample_speed[i] = dji[i].feedback.output_speed;
        driver_feedback_speed[i] = sample_speed[i];
    }
    for (unsigned i = 0; i < dm.size(); ++i)
    {
        driver_feedback_speed[4 + i] = dm[i].feedback.velocity;
        driver_feedback_speed[6 + i] = qd[i].speed / rpm_per_rad_s;
    }
}

void VirtualRobotRig::update_control()
{
    if (!running)
    {
        BSP_CAN_SetMotionAllowed(true);
        DJIMotor_Group_Enable(&group);
        for (unsigned i = 0; i < dm.size(); ++i)
            require(DMMotor_Enable(&dm[i]) && QD4310_Enable(&qd[i]), "伺服电机未能提交使能命令。");
        running = true;
    }
    SpinMode_Set_Spin_Mode(&spin, command.mode);
    SpinMode_Set_theta(&spin, command.theta);
    SpinMode_Set_MoveTarget(&spin, command.vx, command.vy, command.vw);
    SpinMode_TIM_Calculate_PeriodElapsedCallback(&spin);
    spin_output = SpinMode_Get_Output(&spin);
    const float x = spin_output.x, y = spin_output.y, yaw = 0.30f * spin_output.w;
    wheel_target = {x - y - yaw, x + y + yaw, x + y - yaw, x - y + yaw};
    for (unsigned i = 0; i < wheel_target.size(); ++i)
    {
        // 轮序依次为左前、右前、左后、右后。轮速均约定为车轮向前滚动时取正。
        wheel_target[i] /= 0.075f;
        PID_Set_Target(&wheel_pid[i], wheel_target[i]);
        PID_Set_Now(&wheel_pid[i], sample_speed[i]);
        PID_TIM_Calculate_PeriodElapsedCallback(&wheel_pid[i]);
        power_input.desired_torque_nm[i] = PID_Get_Out(&wheel_pid[i]);
        power_input.speed_rad_s[i] = sample_speed[i];
    }
    power_input.power_limit_w = command.budget_w;
    require(PowerControl_Get_Model_Coefficients(&power, &friction_used, &copper_used) &&
            PowerControl_Set_Input(&power, &power_input) && PowerControl_TIM_Calculate_PeriodElapsedCallback(&power),
            "功率控制器未能处理本周期的四轮输入。");
    power_output = PowerControl_Get_Output(&power);
    const float *torque = power_output.torque_nm;
    DJIMotor_Group_Update(&group, torque[0] * raw_per_nm, torque[1] * raw_per_nm,
                 torque[2] * raw_per_nm, torque[3] * raw_per_nm);
    require(DJIMotor_Group_Send(&group), "DJI 电机组帧未能发布到周期槽。");
    for (unsigned i = 0; i < dm.size(); ++i)
    {
        // 两条辅助总线各带两台随动轴，分别跟随前轮和后轮，覆盖速度协议及其单位换算。
        DMMotor_SetSpeed(&dm[i], std::clamp(wheel_target[i], -30.0f, 30.0f));
        require(QD4310_SetSpeed(&qd[i], wheel_target[2 + i] * rpm_per_rad_s),
                "QDrive 速度帧未能发布到周期槽。");
    }
}

void VirtualRobotRig::update_identification()
{
    double measured = static_power_w;
    for (unsigned i = 0; i < dji.size(); ++i)
    {
        if (DJIMotor_Get_Last_Feedback_Timestamp_Us(&dji[i]) != hil_hal::now_us())
            return;
        const double torque = sample_torque[i], speed = sample_speed[i];
        measured += torque * speed + true_friction * std::abs(speed) + true_copper * torque * torque;
    }
    // 功率表与驱动反馈使用同一采样时刻，另叠加峰值四毫瓦的确定性测量纹波。
    measured_power_w = static_cast<float>(measured + 0.004 * std::sin(0.37 * step_count));
    identification_accepted = PowerControl_Update_Identification(&power, measured_power_w, sample_torque.data(), sample_speed.data());
    require(PowerControl_Get_Model_Coefficients(&power, &friction_estimate, &copper_estimate), "无法读取辨识后的损耗系数。");
}

void VirtualRobotRig::transfer()
{
    BSP_CAN_Recover();
    BSP_CAN_SendAsync();
    BSP_CAN_SendPer();
    for (unsigned bus = 1; bus <= 3; ++bus)
    {
        hil_hal::Frame frame{};
        while (hil_hal::pop_tx(bus, frame))
            receive_command(bus, frame);
    }
}

void VirtualRobotRig::receive_command(unsigned bus, const hil_hal::Frame &frame)
{
    if (frame.id >= 0x710 && frame.id <= 0x712)
        return;
    const auto &data = frame.data;
    if (bus == 1)
    {
        require(frame.id == 0x200 && frame.len == 8, "DJI 总线收到不符合分组协议的命令。");
        for (unsigned i = 0; i < dji.size(); ++i)
        {
            wire_target[i] = signed16(data[2 * i], data[2 * i + 1]) / raw_per_nm;
            wire_updated_us[i] = hil_hal::now_us();
        }
        return;
    }
    if (bus == 2)
    {
        require(frame.id == 0x201 || frame.id == 0x202, "达妙速度模式的发送标识符错误。");
        const unsigned node = frame.id - 0x201;
        if (frame.len == 8)
        {
            require(std::all_of(data.begin(), data.begin() + 7, [](uint8_t b){ return b == 0xFF; }) &&
                    (data[7] == 0xFC || data[7] == 0xFD), "达妙管理帧的操作码或前导字节错误。");
            servo_enabled[node] = data[7] == 0xFC;
            wire_target[4 + node] = 0.0f;
        }
        else
        {
            require(frame.len == 4 && servo_enabled[node], "达妙速度帧长度错误或驱动器尚未使能。");
            const uint32_t bits = uint32_t(data[0]) | (uint32_t(data[1]) << 8) |
                                  (uint32_t(data[2]) << 16) | (uint32_t(data[3]) << 24);
            float value;
            static_assert(sizeof(value) == sizeof(bits));
            std::memcpy(&value, &bits, sizeof(value));
            require(std::isfinite(value), "达妙速度命令不是有限数值。");
            wire_target[4 + node] = value;
        }
        wire_updated_us[4 + node] = hil_hal::now_us();
        return;
    }
    require((frame.id == 0x401 || frame.id == 0x402) && frame.len == 3, "QDrive 发送标识符或命令长度错误。");
    const unsigned node = frame.id - 0x401;
    if (data[0] == QD4310_CMD_ENABLE || data[0] == QD4310_CMD_DISABLE)
    {
        require(data[1] == 0 && data[2] == 0, "QDrive 管理命令的保留字段不为零。");
        servo_enabled[2 + node] = data[0] == QD4310_CMD_ENABLE;
        wire_target[6 + node] = 0.0f;
    }
    else
    {
        require(data[0] == QD4310_CMD_SPEED && servo_enabled[2 + node], "QDrive 收到无效或未经使能的速度命令。");
        wire_target[6 + node] = signed16(data[2], data[1]) * (1000.0f / 32767.0f);
    }
    wire_updated_us[6 + node] = hil_hal::now_us();
}
