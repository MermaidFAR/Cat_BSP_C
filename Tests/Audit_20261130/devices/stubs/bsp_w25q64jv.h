#ifndef AUDIT_DEVICES_FLASH_H
#define AUDIT_DEVICES_FLASH_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint8_t unused; } Struct_W25Q64JV;
static Struct_W25Q64JV BSP_W25Q64JV;
static inline bool W25Q64JV_Is_Initialized(const Struct_W25Q64JV *self) { (void)self; return false; }

#endif
