#include "gd32f30x.h"
enum { RCU_AF, RCU_GPIOA, RCU_GPIOB, RCU_TIMER0, RCU_TIMER5 };
void rcu_periph_clock_enable(uint32_t periph);
