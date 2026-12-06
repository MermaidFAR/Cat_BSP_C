/**
 * @file    alg_pulse.h
 * @brief   按毫秒周期分发回调。条目的 period_ms 必须非零，callback 必须有效。
 */

#ifndef ALG_PULSE_H
#define ALG_PULSE_H
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct Struct_Pulse_Entry
{
    uint16_t period_ms;
    void (*callback)(void);
} Struct_Pulse_Entry;

typedef Struct_Pulse_Entry PulseEntry_t;

void Pulse_Dispatch(const PulseEntry_t *entries, size_t entry_count, uint32_t tick_ms);

#ifdef __cplusplus
}
#endif

#endif /* ALG_PULSE_H */
