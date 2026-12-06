#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
extern unsigned interrupt_mask;
static inline uint32_t SYS_Enter_Critical(void)
{
    unsigned saved = interrupt_mask;
    interrupt_mask = 1;
    return saved;
}
static inline void SYS_Exit_Critical(uint32_t saved) { interrupt_mask = saved; }
#ifdef __cplusplus
}
#endif
