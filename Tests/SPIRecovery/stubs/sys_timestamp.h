#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
extern uint64_t test_now_us;
static inline uint64_t SYS_Timestamp_Get_Now_Microsecond(void) { return test_now_us; }
static inline uint64_t SYS_Timestamp_Get_Current_Timestamp(void) { return test_now_us; }
#ifdef __cplusplus
}
#endif
