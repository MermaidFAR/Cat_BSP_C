#pragma once
#include <stdint.h>
extern unsigned interrupt_mask;
static inline uint32_t __get_PRIMASK(void) { return interrupt_mask; }
static inline void __disable_irq(void) { interrupt_mask = 1U; }
static inline void __DMB(void) {}
static inline void __set_PRIMASK(uint32_t saved) { interrupt_mask = saved; }
