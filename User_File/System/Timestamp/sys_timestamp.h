#ifndef SYS_TIMESTAMP_H
#define SYS_TIMESTAMP_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Bind a 1 MHz timer with a one-hour update period before reading the clock. */
void SYS_Timestamp_Init(TIM_HandleTypeDef *htim);
uint64_t SYS_Timestamp_Get_Current_Timestamp(void);
float SYS_Timestamp_Get_Now_Second(void);
float SYS_Timestamp_Get_Now_Millisecond(void);
uint64_t SYS_Timestamp_Get_Now_Microsecond(void);
uint64_t SYS_Timestamp_Get_Microsecond(void);
void SYS_Timestamp_TIM_3600s_PeriodElapsedCallback(void);
void SYS_Timestamp_Delay_Second(uint32_t seconds);
void SYS_Timestamp_Delay_Millisecond(uint32_t milliseconds);
void SYS_Timestamp_Delay_Microsecond(uint32_t microseconds);

typedef struct Struct_Time
{
    int64_t Microsecond;
} Struct_Time;

Struct_Time Time_From_Microseconds(int64_t microseconds);
Struct_Time Time_From_Parts(int32_t seconds, int16_t milliseconds, int16_t microseconds);
Struct_Time Time_Add(Struct_Time left, Struct_Time right);
Struct_Time Time_Sub(Struct_Time left, Struct_Time right);
Struct_Time Time_Scale(Struct_Time time, float factor);
Struct_Time Time_Div(Struct_Time time, float divisor);
int Time_Compare(Struct_Time left, Struct_Time right);
float Time_Get_Second(Struct_Time time);
float Time_Get_Millisecond(Struct_Time time);
int64_t Time_Get_Microsecond(Struct_Time time);

#ifdef __cplusplus
}
#endif
#endif
