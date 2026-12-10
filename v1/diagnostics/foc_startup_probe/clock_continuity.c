/* Reproduce the first scheduler tick against the actual encoder driver.
 * Platform counter functions are extracted verbatim from the board adapter.
 */
#include "mock.h"
#include "../../UserLib/AS5047P.c"
#include "L2_Core/Runtime/foc_task_scheduler.h"
#include "L3_Hal/foc_platform_api.h"
#include <stdio.h>
#include "platform_counter.inc"

static void check_encoder_after_pwm_preemption(void)
{
    /* ADC can preempt the lower-priority TIMER5 callback here. */
    mock_ipsr = 34U;
    (void)AS5047_GetAngleF(0);
    printf("first tick: cycle=%lu sample=%lu encoder_valid=%u\n",
           (unsigned long)mock_dwt.CYCCNT, (unsigned long)s_sampleCycle,
           (unsigned)AS5047_AngleValid);
    assert(AS5047_AngleValid != 0U);
}

int main(void)
{
    control_scheduler_t scheduler;
    setvbuf(stdout, NULL, _IONBF, 0);
    /* Valid sample near the end of startup, well before normal wraparound. */
    mock_dwt.CYCCNT = 120000000U;
    mock_reply[3] = 100U | (Parity_bit_Calculate(100U) ? 0x8000U : 0U);
    AS5047_Init();
    assert(AS5047_AngleValid != 0U);
    ControlScheduler_Init(&scheduler);
    ControlScheduler_SetCallback(&scheduler, FOC_TASK_RATE_FAST_CONTROL,
                                 check_encoder_after_pwm_preemption);
    ControlScheduler_RunTick(&scheduler);
    puts("PASS: first scheduler tick preserves the encoder timebase");
    return 0;
}
