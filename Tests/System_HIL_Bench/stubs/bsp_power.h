#ifndef HIL_BSP_POWER_H
#define HIL_BSP_POWER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Struct_Power
{
    bool initialized;
} Struct_Power;

extern Struct_Power BSP_Power;
bool Power_Is_Initialized(const Struct_Power *self);
bool Power_Get_Voltage_Sample(const Struct_Power *self, float *voltage, uint64_t *timestamp);

#ifdef __cplusplus
}
#endif
#endif
