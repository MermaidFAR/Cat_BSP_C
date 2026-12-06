#ifndef HIL_BSP_W25Q64JV_H
#define HIL_BSP_W25Q64JV_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct Struct_W25Q64JV
{
    bool initialized;
} Struct_W25Q64JV;

extern Struct_W25Q64JV BSP_W25Q64JV;
bool W25Q64JV_Is_Initialized(const Struct_W25Q64JV *self);


#ifdef __cplusplus
}
#endif
#endif
