#pragma once
#include <stdint.h>

extern uint64_t test_time_us;
static inline uint64_t SYS_Timestamp_Get_Current_Timestamp(void)
{
    return test_time_us;
}
static inline void SYS_Timestamp_Delay_Microsecond(uint32_t delay)
{
    test_time_us += delay;
}
