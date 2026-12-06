#ifndef AUDIT_DEVICES_POWER_H
#define AUDIT_DEVICES_POWER_H

#include <stdint.h>

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t unused; } Struct_Power;
static Struct_Power BSP_Power;
static inline bool Power_Is_Initialized(const Struct_Power *self) { (void)self; return false; }
static inline bool Power_Get_Voltage_Sample(const Struct_Power *self, float *voltage, uint64_t *timestamp)
{
    (void) self;
    *voltage = 0.0f;
    *timestamp = 0;
    return false;
}

#endif
