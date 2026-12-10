/* Executes the real BSP timer initializer against recorded peripheral calls.
 * The timer/ADC edge model checks the digital sampling window; motor response
 * and amplifier settling still require the board trace.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_tim.h"
#include "LS_Config/foc_cfg_init_values.h"

uint32_t SystemCoreClock = BSP_TIM_TIMER_CLOCK_HZ;
static timer_parameter_struct configured;
static timer_break_parameter_struct break_config;
static timer_oc_parameter_struct channels[4];
static uint16_t modes[4], shadows[4];
static uint32_t compares[4], trigger;
static unsigned main_output_enabled;

void rcu_periph_clock_enable(uint32_t p) { (void)p; }
void gpio_pin_remap_config(uint32_t r, ControlStatus s) { (void)r; (void)s; }
void gpio_init(uint32_t p, uint32_t m, uint32_t s, uint32_t pins)
{ (void)p; (void)m; (void)s; assert((pins & BIT(11)) == 0); }
void timer_deinit(uint32_t t) { (void)t; }
void timer_disable(uint32_t t) { (void)t; }
void timer_primary_output_config(uint32_t t, ControlStatus s)
{ (void)t; main_output_enabled = s; }
void timer_struct_para_init(timer_parameter_struct *p) { memset(p, 0, sizeof(*p)); }
void timer_init(uint32_t t, timer_parameter_struct *p) { (void)t; configured = *p; }
void timer_auto_reload_shadow_enable(uint32_t t) { (void)t; }
void timer_master_output_trigger_source_select(uint32_t t, uint32_t s)
{ (void)t; trigger = s; }
void timer_channel_output_struct_para_init(timer_oc_parameter_struct *p)
{ memset(p, 0, sizeof(*p)); }
void timer_channel_output_config(uint32_t t, uint16_t ch, timer_oc_parameter_struct *p)
{ (void)t; channels[ch] = *p; }
void timer_channel_output_mode_config(uint32_t t, uint16_t ch, uint16_t mode)
{ (void)t; modes[ch] = mode; }
void timer_channel_output_pulse_value_config(uint32_t t, uint16_t ch, uint32_t pulse)
{ (void)t; compares[ch] = pulse; }
void timer_channel_output_shadow_config(uint32_t t, uint16_t ch, uint16_t s)
{ (void)t; shadows[ch] = s; }
void timer_break_struct_para_init(timer_break_parameter_struct *p)
{ memset(p, 0, sizeof(*p)); }
void timer_break_config(uint32_t t, timer_break_parameter_struct *p)
{ (void)t; break_config = *p; }
void timer_event_software_generate(uint32_t t, uint16_t e) { (void)t; (void)e; }
void timer_flag_clear(uint32_t t, uint32_t f) { (void)t; (void)f; }
void timer_enable(uint32_t t) { (void)t; }
void timer_counter_value_config(uint32_t t, uint16_t v) { (void)t; (void)v; }
void timer_update_event_disable(uint32_t t) { (void)t; }
void timer_update_event_enable(uint32_t t) { (void)t; }
void timer_interrupt_disable(uint32_t t, uint32_t f) { (void)t; (void)f; }
void timer_interrupt_enable(uint32_t t, uint32_t f) { (void)t; (void)f; }
void timer_interrupt_flag_clear(uint32_t t, uint32_t f) { (void)t; (void)f; }
FlagStatus timer_interrupt_flag_get(uint32_t t, uint32_t f)
{ (void)t; (void)f; return RESET; }
void nvic_irq_enable(uint32_t irq, uint8_t p, uint8_t s)
{ (void)irq; (void)p; (void)s; }

/* Reference-manual PWM1: low below CCR on ascent, high above CCR on descent.
 * Only the rising edge starts an inserted ADC conversion.
 */
static unsigned trigger_level(unsigned phase)
{
    unsigned arr = configured.period;
    unsigned count = phase <= arr ? phase : 2U * arr - phase;
    if (trigger == TIMER_TRI_OUT_SRC_UPDATE)
        return phase == 0; /* Measured board update at bottom, RCR=1. */
    assert(trigger == TIMER_TRI_OUT_SRC_O3CPRE);
    assert(modes[3] == TIMER_OC_MODE_PWM1);
    return phase <= arr ? count >= compares[3] : count > compares[3];
}

int main(void)
{
    unsigned phase, rising_edges = 0, trigger_phase = 0;
    unsigned arr, period, previous = 0, max_ccr, dead_ticks, settle_ticks;
    /* Both ADCs acquire simultaneously for 13.5 clocks at 20 MHz, then convert.
     * 1 us extra settling allowance is a budget, not a measured amplifier spec.
     */
    const unsigned acquisition_ticks = 81, conversion_ticks = 156;
    setvbuf(stdout, NULL, _IONBF, 0);
    assert(BSP_TIM_PWM_Init(&htim0) == BSP_TIM_OK);
    assert(main_output_enabled == 0);
    assert(configured.alignedmode == TIMER_COUNTER_CENTER_BOTH);
    assert(configured.repetitioncounter == 1);
    assert(configured.prescaler == 0);
    arr = configured.period;
    period = 2U * arr;
    for (phase = 0; phase < period; phase++) {
        unsigned level = trigger_level(phase);
        if (level && !previous) { ++rising_edges; trigger_phase = phase; }
        previous = level;
    }
    max_ccr = (unsigned)((arr + 1U) * FOC_SVPWM_MAX_DUTY_CYCLE + 0.5f);
    dead_ticks = (unsigned)((uint64_t)BSP_TIM_PWM_DEADTIME_NS *
                           BSP_TIM_TIMER_CLOCK_HZ / 1000000000ULL);
    settle_ticks = BSP_TIM_TIMER_CLOCK_HZ / 1000000U;
    printf("sampling: trigger_phase=%u ARR=%u max_CCR=%u edges/period=%u dead_ticks=%u\n",
           trigger_phase, arr, max_ccr, rising_edges, dead_ticks);
    if (rising_edges != 1 || trigger_phase <= max_ccr + dead_ticks + settle_ticks ||
        trigger_phase + acquisition_ticks >= period - max_ccr ||
        trigger_phase + conversion_ticks >= period) {
        puts("FAIL: ADC acquisition is outside the settled all-low-side conduction window");
        return 1;
    }
    assert(channels[3].outputstate == TIMER_CCX_DISABLE);
    assert(channels[3].outputnstate == TIMER_CCXN_DISABLE);
    assert(break_config.deadtime == dead_ticks);
    for (phase = 0; phase < 3; phase++) {
        assert(channels[phase].outputstate == TIMER_CCX_ENABLE);
        assert(channels[phase].outputnstate == TIMER_CCXN_ENABLE);
        assert(modes[phase] == TIMER_OC_MODE_PWM0);
        assert(shadows[phase] == TIMER_OC_SHADOW_ENABLE);
        assert(compares[phase] == 1500);
    }
    puts("PASS: one ADC rising edge per PWM period, valid acquisition window, no CH3 pin output");
    return 0;
}
