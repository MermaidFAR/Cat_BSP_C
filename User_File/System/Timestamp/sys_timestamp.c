#include "sys_timestamp.h"
#include "sys_critical.h"
#include <math.h>

#define TIM_PERIOD_US UINT64_C(3600000000)

static TIM_HandleTypeDef *tim_handler;
static volatile uint32_t overflow_count;

void SYS_Timestamp_Init(TIM_HandleTypeDef *htim)
{
    tim_handler = htim;
}

void SYS_Timestamp_TIM_3600s_PeriodElapsedCallback(void)
{
    ++overflow_count;
}

uint64_t SYS_Timestamp_Get_Current_Timestamp(void)
{
    const uint32_t primask = SYS_Enter_Critical();
    uint32_t overflow = overflow_count;
    uint32_t counter = tim_handler->Instance->CNT;
    /* An update can precede its ISR. Read the post-wrap counter in that case. */
    if (__HAL_TIM_GET_FLAG(tim_handler, TIM_FLAG_UPDATE) != RESET)
    {
        counter = tim_handler->Instance->CNT;
        ++overflow;
    }
    SYS_Exit_Critical(primask);
    return (uint64_t)overflow * TIM_PERIOD_US + counter;
}

float SYS_Timestamp_Get_Now_Second(void)
{
    return (float)SYS_Timestamp_Get_Current_Timestamp() / 1000000.0f;
}

float SYS_Timestamp_Get_Now_Millisecond(void)
{
    return (float)SYS_Timestamp_Get_Current_Timestamp() / 1000.0f;
}

uint64_t SYS_Timestamp_Get_Now_Microsecond(void)
{
    return SYS_Timestamp_Get_Current_Timestamp();
}

uint64_t SYS_Timestamp_Get_Microsecond(void)
{
    return SYS_Timestamp_Get_Current_Timestamp();
}

static void delay_us(uint64_t duration)
{
    const uint64_t start = SYS_Timestamp_Get_Current_Timestamp();
    while (SYS_Timestamp_Get_Current_Timestamp() - start < duration)
    {
    }
}

void SYS_Timestamp_Delay_Second(uint32_t seconds)
{
    delay_us((uint64_t)seconds * 1000000U);
}

void SYS_Timestamp_Delay_Millisecond(uint32_t milliseconds)
{
    delay_us((uint64_t)milliseconds * 1000U);
}

void SYS_Timestamp_Delay_Microsecond(uint32_t microseconds)
{
    delay_us(microseconds);
}

Struct_Time Time_From_Microseconds(int64_t microseconds)
{
    return (Struct_Time){microseconds};
}

Struct_Time Time_From_Parts(int32_t seconds, int16_t milliseconds, int16_t microseconds)
{
    return Time_From_Microseconds((int64_t)seconds * 1000000 + (int64_t)milliseconds * 1000 + microseconds);
}

Struct_Time Time_Add(Struct_Time left, Struct_Time right)
{
    return Time_From_Microseconds(left.Microsecond + right.Microsecond);
}

Struct_Time Time_Sub(Struct_Time left, Struct_Time right)
{
    return Time_From_Microseconds(left.Microsecond - right.Microsecond);
}

static int64_t saturate_microseconds(float value)
{
    if (value >= 0x1p63f)
        return INT64_MAX;
    if (value <= -0x1p63f)
        return INT64_MIN;
    return (int64_t)value;
}

Struct_Time Time_Scale(Struct_Time time, float factor)
{
    return Time_From_Microseconds(isfinite(factor) ? saturate_microseconds((float)time.Microsecond * factor) : 0);
}

Struct_Time Time_Div(Struct_Time time, float divisor)
{
    return Time_From_Microseconds(isfinite(divisor) && divisor != 0.0f ?
                                  saturate_microseconds((float)time.Microsecond / divisor) : 0);
}

int Time_Compare(Struct_Time left, Struct_Time right)
{
    return (left.Microsecond > right.Microsecond) - (left.Microsecond < right.Microsecond);
}

float Time_Get_Second(Struct_Time time)
{
    return (float)time.Microsecond / 1000000.0f;
}

float Time_Get_Millisecond(Struct_Time time)
{
    return (float)time.Microsecond / 1000.0f;
}

int64_t Time_Get_Microsecond(Struct_Time time)
{
    return time.Microsecond;
}
