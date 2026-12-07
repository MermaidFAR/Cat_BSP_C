/**
 * @file alg_trajectory.c
 * @author zzm
 * @brief 通过中间速度求解单轴分段恒 jerk 轨迹
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_trajectory.h"
#include "alg_basic.h"

static void Trajectory_Build_Velocity(const Struct_Trajectory *self, double velocity, double acceleration,
                                      double target, Struct_Trajectory_Segment segment[3]);
static double Trajectory_Build_Position(const Struct_Trajectory *self, double middle_velocity,
                                        double cruise_time, Struct_Trajectory_Profile *profile);
static bool Trajectory_Plan_Position(const Struct_Trajectory *self, Struct_Trajectory_Profile *profile);
static bool Trajectory_Plan_Velocity(const Struct_Trajectory *self, Struct_Trajectory_Profile *profile);
static bool Trajectory_Check_Profile(const Struct_Trajectory *self, const Struct_Trajectory_Profile *profile,
                                     double distance);
static void Trajectory_Advance(Struct_Trajectory *self);
static Struct_Trajectory_State Trajectory_Integrate(const Struct_Trajectory_State *state, double jerk,
                                                    double time);

bool Trajectory_Init(Struct_Trajectory *self, float velocity_max, float acceleration_max, float jerk_max,
                     float d_t)
{
    if (Basic_Math_Is_Invalid_Float(velocity_max) || velocity_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(acceleration_max) || acceleration_max <= 0.0f ||
        Basic_Math_Is_Invalid_Float(jerk_max) || jerk_max <= 0.0f || Basic_Math_Is_Invalid_Float(d_t) ||
        d_t <= 0.0f)
    {
        return (false);
    }

    self->State = (Struct_Trajectory_State){0};
    self->Velocity_Max = velocity_max;
    self->Acceleration_Max = acceleration_max;
    self->Jerk_Max = jerk_max;
    self->D_T = d_t;
    self->Status = TRAJECTORY_FINISHED;
    return (Trajectory_Reset(self, 0.0f, 0.0f, 0.0f));
}

/**
 * @brief 对齐合法初始状态; 运动中 Reset 后默认保持该速度并将加速度平滑收至零
 * @details 校验 \f$ |v_0| \le v_{\max} \f$、\f$ |a_0| \le a_{\max} \f$ 及加速度以最大加加速度归零时的速度极值：
 * \f[
 * v_{\mathrm{peak}} = v_0 + \frac{a_0 |a_0|}{2 j_{\max}}, \qquad |v_{\mathrm{peak}}| \le v_{\max}
 * \f]
 * @return 失败时保留原状态和轨迹
 */
bool Trajectory_Reset(Struct_Trajectory *self, float position, float velocity, float acceleration)
{
    if (self->Status == TRAJECTORY_UNINITIALIZED || Basic_Math_Is_Invalid_Float(position) ||
        Basic_Math_Is_Invalid_Float(velocity) || Basic_Math_Is_Invalid_Float(acceleration) ||
        (double) fabsf(velocity) > self->Velocity_Max ||
        (double) fabsf(acceleration) > self->Acceleration_Max)
    {
        return (false);
    }
    double initial_acceleration = acceleration;
    double peak_velocity =
        (double) velocity + initial_acceleration * fabs(initial_acceleration) / (2.0 * self->Jerk_Max);
    if (fabs(peak_velocity) > self->Velocity_Max)
    {
        return (false);
    }

    Struct_Trajectory_State previous = self->State;
    self->State.Position = position;
    self->State.Velocity = velocity;
    self->State.Acceleration = acceleration;
    Struct_Trajectory_Profile candidate = {0};
    Trajectory_Build_Velocity(self, self->State.Velocity, self->State.Acceleration, self->State.Velocity,
                              candidate.Segment);
    candidate.Length = 3;
    candidate.End_Velocity = self->State.Velocity;
    Struct_Trajectory_State end = {0.0, self->State.Velocity, self->State.Acceleration};
    for (uint8_t i = 0; i < candidate.Length; i++)
    {
        end = Trajectory_Integrate(&end, candidate.Segment[i].Jerk, candidate.Segment[i].Duration);
    }
    candidate.End_Position = self->State.Position + end.Position;
    if (!Trajectory_Check_Profile(self, &candidate, end.Position))
    {
        self->State = previous;
        return (false);
    }
    self->Segment_Start = self->State;
    self->Profile = candidate;
    self->Segment_Time = 0.0;
    self->Segment_Index = 0;
    self->Target_Type = TRAJECTORY_TARGET_VELOCITY;
    self->Target = velocity;
    self->Target_Changed = false;
    self->Status = acceleration == 0.0f ? TRAJECTORY_FINISHED : TRAJECTORY_RUNNING;
    return (true);
}

bool Trajectory_Set_Target_Position(Struct_Trajectory *self, float position)
{
    if (self->Status == TRAJECTORY_UNINITIALIZED || Basic_Math_Is_Invalid_Float(position))
    {
        return (false);
    }
    if (self->Target_Type != TRAJECTORY_TARGET_POSITION || self->Target != (double) position ||
        self->Status == TRAJECTORY_ERROR)
    {
        self->Target_Type = TRAJECTORY_TARGET_POSITION;
        self->Target = position;
        self->Target_Changed = true;
        self->Status = TRAJECTORY_RUNNING;
    }
    return (true);
}

bool Trajectory_Set_Target_Velocity(Struct_Trajectory *self, float velocity)
{
    if (self->Status == TRAJECTORY_UNINITIALIZED || Basic_Math_Is_Invalid_Float(velocity) ||
        (double) fabsf(velocity) > self->Velocity_Max)
    {
        return (false);
    }
    if (self->Target_Type != TRAJECTORY_TARGET_VELOCITY || self->Target != (double) velocity ||
        self->Status == TRAJECTORY_ERROR)
    {
        self->Target_Type = TRAJECTORY_TARGET_VELOCITY;
        self->Target = velocity;
        self->Target_Changed = true;
        self->Status = TRAJECTORY_RUNNING;
    }
    return (true);
}

/**
 * @brief 恒加加速度段精确积分（持续时间 \f$ \tau \f$，加加速度 \f$ j \f$）。
 * \f[
 * \begin{aligned}
 * p(\tau) &= p_0 + v_0 \tau + \frac{1}{2} a_0 \tau^2 + \frac{1}{6} j \tau^3 \\
 * v(\tau) &= v_0 + a_0 \tau + \frac{1}{2} j \tau^2 \\
 * a(\tau) &= a_0 + j \tau
 * \end{aligned}
 * \f]
 */
static Struct_Trajectory_State Trajectory_Integrate(const Struct_Trajectory_State *state, double jerk,
                                                    double time)
{
    Struct_Trajectory_State out;
    out.Position =
        state->Position + time * (state->Velocity + time * (state->Acceleration / 2.0 + time * jerk / 6.0));
    out.Velocity = state->Velocity + time * (state->Acceleration + time * jerk / 2.0);
    out.Acceleration = state->Acceleration + time * jerk;
    return (out);
}

/**
 * @brief 从任意合法 v/a 过渡到目标速度及零加速度, 最多三个恒 jerk 段
 * @details 令 \f$ \Delta v = v_{\mathrm{target}} - v_0 \f$、自然归零速度增量 \f$ \Delta v_0 = \dfrac{a_0 |a_0|}{2 j_{\max}} \f$，
 * 方向符号 \f$ \sigma = +1 \f$（\f$ \Delta v \ge \Delta v_0 \f$）或 \f$ -1 \f$（\f$ \Delta v < \Delta v_0 \f$）：
 * \f[
 * \begin{aligned}
 * a_{\mathrm{tri}} &= \sqrt{\max\!\left(0,\; \sigma j_{\max}\Delta v + \frac{a_0^2}{2}\right)}, \qquad
 * a_{\mathrm{peak}} = \min(a_{\max}, a_{\mathrm{tri}}) \\
 * T_1 &=
 * \begin{cases}
 * \max\!\left(0,\; \dfrac{\sigma \Delta v - (a_{\max}^2 - a_0^2 / 2)/j_{\max}}{a_{\max}}\right), & a_{\mathrm{tri}} > a_{\max} \\
 * 0, & a_{\mathrm{tri}} \le a_{\max}
 * \end{cases} \\
 * T_0 &= \max\!\left(0,\; \frac{a_{\mathrm{peak}} - \sigma a_0}{j_{\max}}\right), \quad j_0 = +\sigma j_{\max}, \qquad
 * j_1 = 0, \qquad
 * T_2 = \frac{a_{\mathrm{peak}}}{j_{\max}}, \quad j_2 = -\sigma j_{\max}
 * \end{aligned}
 * \f]
 */
static void Trajectory_Build_Velocity(const Struct_Trajectory *self, double velocity, double acceleration,
                                      double target, Struct_Trajectory_Segment segment[3])
{
    double delta = target - velocity;
    double natural_delta = acceleration * fabs(acceleration) / (2.0 * self->Jerk_Max);
    double direction = delta >= natural_delta ? 1.0 : -1.0;
    double oriented_acceleration = direction * acceleration;
    double peak_squared = direction * self->Jerk_Max * delta + acceleration * acceleration / 2.0;
    double peak = sqrt(fmax(0.0, peak_squared));
    double hold_time = 0.0;
    if (peak > self->Acceleration_Max)
    {
        peak = self->Acceleration_Max;
        hold_time =
            (direction * delta - (peak * peak - acceleration * acceleration / 2.0) / self->Jerk_Max) / peak;
    }
    segment[0].Duration = fmax(0.0, (peak - oriented_acceleration) / self->Jerk_Max);
    segment[0].Jerk = direction * self->Jerk_Max;
    segment[1].Duration = fmax(0.0, hold_time);
    segment[1].Jerk = 0.0;
    segment[2].Duration = peak / self->Jerk_Max;
    segment[2].Jerk = -direction * self->Jerk_Max;
}

static double Trajectory_Build_Position(const Struct_Trajectory *self, double middle_velocity,
                                        double cruise_time, Struct_Trajectory_Profile *profile)
{
    Trajectory_Build_Velocity(self, self->State.Velocity, self->State.Acceleration, middle_velocity,
                              profile->Segment);
    profile->Segment[3].Duration = cruise_time;
    profile->Segment[3].Jerk = 0.0;
    Trajectory_Build_Velocity(self, middle_velocity, 0.0, 0.0, &profile->Segment[4]);
    profile->Length = 7;
    profile->End_Velocity = 0.0;
    Struct_Trajectory_State state = {0.0, self->State.Velocity, self->State.Acceleration};
    for (uint8_t i = 0; i < profile->Length; i++)
    {
        if (i == 3)
        {
            // 第一段速度过渡的终态 a=0, 避免舍入残差在长匀速段累积。
            state.Acceleration = 0.0;
        }
        state = Trajectory_Integrate(&state, profile->Segment[i].Jerk, profile->Segment[i].Duration);
    }
    return (state.Position);
}

/**
 * @brief 规划 7 段零终速位置轨迹，求解 \f$ \Delta p(v_m, T_{\mathrm{cruise}}) = p_{\mathrm{target}} - p_0 \f$。
 * @details 令 \f$ \Delta p_{\max} = \Delta p(+v_{\max}, 0) \f$、\f$ \Delta p_{\min} = \Delta p(-v_{\max}, 0) \f$：
 * \f[
 * (v_m, T_{\mathrm{cruise}}) =
 * \begin{cases}
 * \left(+v_{\max},\; \dfrac{\Delta p - \Delta p_{\max}}{v_{\max}}\right), & \Delta p \ge \Delta p_{\max} \\
 * \left(-v_{\max},\; \dfrac{\Delta p_{\min} - \Delta p}{v_{\max}}\right), & \Delta p \le \Delta p_{\min} \\
 * \left(v_m^*,\; 0\right), & \Delta p_{\min} < \Delta p < \Delta p_{\max}
 * \end{cases}
 * \f]
 * 其中中间速度 \f$ v_m^* \in [-v_{\max}, v_{\max}] \f$ 在 \f$ \Delta p(v_m^*, 0) = \Delta p \f$ 处由至多 64 次二分求得；
 * 达到浮点精度极限时，在非零 \f$ v_m^* \f$ 下以匀速巡航段 \f$ T_{\mathrm{cruise}} = (\Delta p - \Delta p(v_m^*, 0)) / v_m^* \f$ 补齐残余位移。
 */
static bool Trajectory_Plan_Position(const Struct_Trajectory *self, Struct_Trajectory_Profile *profile)
{
    double distance = self->Target - self->State.Position;
    double lower = -self->Velocity_Max;
    double upper = self->Velocity_Max;
    double upper_distance = Trajectory_Build_Position(self, upper, 0.0, profile);
    if (distance >= upper_distance)
    {
        Trajectory_Build_Position(self, upper, (distance - upper_distance) / self->Velocity_Max, profile);
    }
    else
    {
        double lower_distance = Trajectory_Build_Position(self, lower, 0.0, profile);
        if (distance <= lower_distance)
        {
            Trajectory_Build_Position(self, lower, (lower_distance - distance) / self->Velocity_Max, profile);
        }
        else
        {
            double stop_distance = Trajectory_Build_Position(self, 0.0, 0.0, profile);
            if (distance != stop_distance)
            {
                if (distance > stop_distance)
                {
                    lower = 0.0;
                }
                else
                {
                    upper = 0.0;
                }
                // 位移关于中间速度连续; 只依赖异号括区, 不假设全局单调。
                for (uint8_t i = 0; i < 64; i++)
                {
                    double middle = (lower + upper) / 2.0;
                    double trial_distance = Trajectory_Build_Position(self, middle, 0.0, profile);
                    if (trial_distance == distance)
                    {
                        break;
                    }
                    if (middle == lower || middle == upper || i == 63)
                    {
                        // 中间速度达到浮点精度时, 从位移不足一侧用匀速段补齐。
                        middle = distance > stop_distance ? lower : upper;
                        trial_distance = Trajectory_Build_Position(self, middle, 0.0, profile);
                        if (middle != 0.0)
                        {
                            Trajectory_Build_Position(self, middle, (distance - trial_distance) / middle,
                                                      profile);
                        }
                        break;
                    }
                    if (trial_distance < distance)
                    {
                        lower = middle;
                    }
                    else
                    {
                        upper = middle;
                    }
                }
            }
        }
    }
    profile->End_Position = self->Target;
    return (Trajectory_Check_Profile(self, profile, distance));
}

static bool Trajectory_Plan_Velocity(const Struct_Trajectory *self, Struct_Trajectory_Profile *profile)
{
    Trajectory_Build_Velocity(self, self->State.Velocity, self->State.Acceleration, self->Target,
                              profile->Segment);
    profile->Length = 3;
    profile->End_Velocity = self->Target;
    Struct_Trajectory_State state = {0.0, self->State.Velocity, self->State.Acceleration};
    for (uint8_t i = 0; i < profile->Length; i++)
    {
        state = Trajectory_Integrate(&state, profile->Segment[i].Jerk, profile->Segment[i].Duration);
    }
    profile->End_Position = self->State.Position + state.Position;
    return (Trajectory_Check_Profile(self, profile, state.Position));
}

/**
 * @brief 校验候选轨迹各段端点与段内速度极值（\f$ \tau^* = -a_0 / j \in (0, T) \f$ 处 \f$ a(\tau^*) = 0 \f$）以及终态误差容差。
 */
static bool Trajectory_Check_Profile(const Struct_Trajectory *self, const Struct_Trajectory_Profile *profile,
                                     double distance)
{
    Struct_Trajectory_State state = {0.0, self->State.Velocity, self->State.Acceleration};
    double velocity_tolerance = 1.0e-10 * self->Velocity_Max;
    double acceleration_tolerance = 1.0e-10 * self->Acceleration_Max;
    for (uint8_t i = 0; i < profile->Length; i++)
    {
        double time = profile->Segment[i].Duration;
        double jerk = profile->Segment[i].Jerk;
        if (profile->Length == 7 && i == 3)
        {
            if (fabs(state.Acceleration) > acceleration_tolerance)
            {
                return (false);
            }
            state.Acceleration = 0.0;
        }
        if (!isfinite(time) || time < 0.0 || !isfinite(jerk) || fabs(jerk) > self->Jerk_Max)
        {
            return (false);
        }
        if (jerk != 0.0)
        {
            double extremum_time = -state.Acceleration / jerk;
            if (extremum_time > 0.0 && extremum_time < time)
            {
                Struct_Trajectory_State extremum = Trajectory_Integrate(&state, jerk, extremum_time);
                if (fabs(extremum.Velocity) > self->Velocity_Max + velocity_tolerance)
                {
                    return (false);
                }
            }
        }
        state = Trajectory_Integrate(&state, jerk, time);
        if (!isfinite(state.Position) || !isfinite(state.Velocity) || !isfinite(state.Acceleration) ||
            fabs(state.Velocity) > self->Velocity_Max + velocity_tolerance ||
            fabs(state.Acceleration) > self->Acceleration_Max + acceleration_tolerance)
        {
            return (false);
        }
    }
    return (fabs(state.Position - distance) <= 1.0e-9 * (1.0 + fabs(distance)) &&
            fabs(state.Velocity - profile->End_Velocity) <= velocity_tolerance &&
            fabs(state.Acceleration) <= acceleration_tolerance);
}

/**
 * @brief 沿当前分段轨迹精确积分推进一个采样周期 \f$ \Delta t \f$；所有段结束后按终速匀速积分 \f$ p \leftarrow p + v\,\Delta t_{\mathrm{rem}} \f$。
 */
static void Trajectory_Advance(Struct_Trajectory *self)
{
    double remaining = self->D_T;
    while (self->Segment_Index < self->Profile.Length)
    {
        const Struct_Trajectory_Segment *segment = &self->Profile.Segment[self->Segment_Index];
        double available = segment->Duration - self->Segment_Time;
        if (remaining < available)
        {
            self->Segment_Time += remaining;
            self->State = Trajectory_Integrate(&self->Segment_Start, segment->Jerk, self->Segment_Time);
            return;
        }
        remaining -= available;
        self->State = Trajectory_Integrate(&self->Segment_Start, segment->Jerk, segment->Duration);
        self->Segment_Time = 0.0;
        self->Segment_Index++;
        if (self->Profile.Length == 7 && self->Segment_Index == 3)
        {
            self->State.Acceleration = 0.0;
        }
        self->Segment_Start = self->State;
        if (self->Segment_Index == self->Profile.Length)
        {
            // 求解时已检查终态误差, 此处仅消除浮点残差。
            self->State.Position = self->Profile.End_Position;
            self->State.Velocity = self->Profile.End_Velocity;
            self->State.Acceleration = 0.0;
        }
    }
    self->State.Position += self->State.Velocity * remaining;
}

Enum_Trajectory_Status Trajectory_TIM_Calculate_PeriodElapsedCallback(Struct_Trajectory *self)
{
    if (self->Status == TRAJECTORY_UNINITIALIZED)
    {
        return (self->Status);
    }
    if (self->Target_Changed)
    {
        Struct_Trajectory_Profile candidate = {0};
        bool valid = self->Target_Type == TRAJECTORY_TARGET_POSITION
                         ? Trajectory_Plan_Position(self, &candidate)
                         : Trajectory_Plan_Velocity(self, &candidate);
        self->Target_Changed = false;
        if (valid)
        {
            self->Profile = candidate;
            self->Segment_Start = self->State;
            self->Segment_Time = 0.0;
            self->Segment_Index = 0;
            self->Status = TRAJECTORY_RUNNING;
        }
        else
        {
            self->Status = TRAJECTORY_ERROR;
        }
    }
    // 失败时继续已有轨迹, ERROR 保持至新目标或 Reset; 不发布未验证的候选段。
    Trajectory_Advance(self);
    if (self->Status != TRAJECTORY_ERROR)
    {
        self->Status = self->Segment_Index == self->Profile.Length ? TRAJECTORY_FINISHED : TRAJECTORY_RUNNING;
    }
    return (self->Status);
}

void Trajectory_Default_Config(Struct_Trajectory_Config *config)
{
    *config = (Struct_Trajectory_Config){
        .Velocity_Max = 0.0f,
        .Acceleration_Max = 0.0f,
        .Jerk_Max = 0.0f,
        .D_T = 0.001f,
    };
}

float Trajectory_Get_Position(const Struct_Trajectory *self)
{
    return ((float) self->State.Position);
}

float Trajectory_Get_Velocity(const Struct_Trajectory *self)
{
    return ((float) self->State.Velocity);
}

float Trajectory_Get_Acceleration(const Struct_Trajectory *self)
{
    return ((float) self->State.Acceleration);
}

Enum_Trajectory_Status Trajectory_Get_Status(const Struct_Trajectory *self)
{
    return (self->Status);
}
