#ifndef SAMPLING_MOCK_GD32_H
#define SAMPLING_MOCK_GD32_H
#include <stdint.h>
#define BIT(n) (1UL << (n))
#define BITS(a,b) ((0xffffffffUL >> (31U - (b))) & (0xffffffffUL << (a)))
#define TIMER_BASE 0x40000000UL
typedef enum { DISABLE = 0, ENABLE = 1 } ControlStatus;
typedef enum { RESET = 0, SET = 1 } FlagStatus;
extern uint32_t SystemCoreClock;
#define TIMER5_IRQn 54
#endif
