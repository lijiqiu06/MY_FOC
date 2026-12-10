/* Execute the real board guard and sound test against simulated peripherals.
 * The RL plant only exercises the limiter, not the user's motor ratings. */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "bsp_motor_safety.h"
#define BSP_ADC_H
#define BSP_TIM_H
#define SYS_TICK_H
#define GD32F30X_GPIO_H
#define GD32F30X_FWDGT_H
#define GD32F30X_RCU_H
#define RCU_IRC40K 3U
#define TIMER0 0U
#define GPIOA 0U
#define GPIOB 1U
#define GPIO_PIN_8 (1U << 8)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_10 (1U << 10)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
#define TIMER_CCHP_POEN 1U
#define TIMER_EVENT_SRC_UPG 1U
#define BSP_ADC_CURRENT_A_PER_COUNT 0.0134310134f
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define FWDGT_PSC_DIV4 0U
#define SUCCESS 1U
#define DISABLE 0U
#define ENABLE 1U
#define BSP_TIM_OK 0U
#define BSP_TIM_ERROR 1U
#define BSP_TIM_CHANNEL_A 0U
#define BSP_TIM_CHANNEL_B 1U
#define BSP_TIM_CHANNEL_C 2U
#define TIMER_FLAG_UP 1U
typedef unsigned BSP_TIM_StatusTypeDef;
#define BSP_ADC_OK 0U
#define BSP_ADC_NOT_READY 3U
#define BSP_ADC_ERROR 1U
#define BSP_ADC_BUSY 2U
typedef unsigned BSP_ADC_StatusTypeDef;
#define BSP_TIM_STATE_READY 1U
#define BSP_TIM_STATE_RUNNING 2U
static struct { uint32_t CYCCNT, CTRL; } mock_dwt;
static struct { uint32_t DEMCR; } mock_debug;
#define DWT (&mock_dwt)
#define CoreDebug (&mock_debug)
static uint32_t timer_gate;
#define TIMER_CCHP(timer) timer_gate
#define TIMER_CNT(timer) 2800U
#define TIMER_CTL0(timer) 0U
#define TIMER_CTL1(timer) 0U
#define TIMER_CHCTL0(timer) 0U
#define TIMER_CHCTL1(timer) 0U
#define TIMER_CHCTL2(timer) 0U
#define TIMER_CH0CV(timer) (duties[0]*3U)
#define TIMER_CH1CV(timer) (duties[1]*3U)
#define TIMER_CH2CV(timer) (duties[2]*3U)
#define GPIO_ISTAT(port) (timer_gate ? ((port) == GPIOA ? 0U : (7U << 13U)) : 0U)
#define GPIO_CTL1(port) ((port) == GPIOA ? 0x44444BBBU : 0xBBB44444U)
uint32_t SystemCoreClock = 120000000U;
typedef struct { uint16_t IU, IV; } BSP_ADC_CurrentRawTypeDef;
static BSP_ADC_CurrentRawTypeDef raw = {2048U, 2048U};
typedef struct { uint32_t Instance, State; struct { uint32_t Period; } Init; } MockTimer;
typedef MockTimer BSP_TIM_HandleTypeDef;
static MockTimer htim0 = {0U, BSP_TIM_STATE_READY, {2999U}};
static uint16_t duties[3];
static uint16_t plant_duties[3];
static float plant_inductance = 0.00004f;
static float plant_resistance = 0.01f;
static unsigned plant_preload;
static unsigned updates_with_gate, replay_startup, replay_pending;
static unsigned require_low_start, low_start_samples, inject_low_peak;
static unsigned drop_adc_on_gate;
static unsigned zero_samples = 1U, adc_present = 1U, watchdog_feeds;
static unsigned gate_starts, gate_stops, elapsed_ms;
static uint32_t primask;
static float ia, ib, peak_seen;
static uint8_t plant_enabled;
static unsigned vbus_status;
static unsigned vbus_fault_on_gate;
static uint16_t vbus_raw = 1670U;
static uint32_t vbus_mv=14800U;
static void __DMB(void) {}
static uint32_t __get_PRIMASK(void) { return primask; }
static void __disable_irq(void) { primask = 1U; }
static void __set_PRIMASK(uint32_t mask)
{
    primask = mask;
    if (!mask && replay_pending) {
        replay_pending=0U;
        BSP_MotorSafety_OnSample(1023U,1837U);
    }
}
static void timer_primary_output_config(uint32_t timer, unsigned enabled)
{
    (void)timer; timer_gate = enabled;
    if (enabled) {
        ++gate_starts; low_start_samples=0U;
        if (drop_adc_on_gate) adc_present=0U;
        if (require_low_start) {
            printf("gate start: CCR=%u/%u/%u\n",plant_duties[0]*3U,plant_duties[1]*3U,plant_duties[2]*3U);
            fflush(stdout);
            assert(plant_duties[0] == 0U && plant_duties[1] == 0U && plant_duties[2] == 0U);
        }
    } else ++gate_stops;
}
static void gpio_bit_reset(uint32_t port, uint32_t pins) { (void)port; (void)pins; }
static unsigned fwdgt_config(unsigned reload, unsigned prescale)
{ assert(reload == 1000U); (void)prescale; return SUCCESS; }
static void fwdgt_counter_reload(void) { ++watchdog_feeds; }
static void fwdgt_enable(void) {}
static void rcu_osci_on(unsigned clock) { (void)clock; }
static unsigned rcu_osci_stab_wait(unsigned clock) { (void)clock; return SUCCESS; }
static uint32_t BSP_ADC_CurrentGetLatest(BSP_ADC_CurrentRawTypeDef *out)
{ *out = raw; return adc_present ? zero_samples : 0U; }
static unsigned BSP_TIM_PWM_SetDuty3(MockTimer *timer, uint16_t a, uint16_t b, uint16_t c);
static unsigned BSP_TIM_IsValidHandle(const MockTimer *timer) { return timer == &htim0; }
static void timer_update_event_disable(uint32_t timer) { (void)timer; }
static void timer_update_event_enable(uint32_t timer) { (void)timer; }
static void timer_flag_clear(uint32_t timer, uint32_t flag) { (void)timer; (void)flag; }
static void timer_channel_output_pulse_value_config(uint32_t timer, unsigned ch, uint32_t compare)
{ (void)timer; assert(compare <= 3000U && ch < 3U); duties[ch]=(uint16_t)(compare/3U); }
static void delay_1ms(uint32_t ms);
static unsigned BSP_TIM_PWM_Init(MockTimer *timer) { timer->State=BSP_TIM_STATE_READY; timer_gate = 0; return BSP_TIM_OK; }
static unsigned BSP_TIM_PWM_Start(MockTimer *timer)
{ timer->State=BSP_TIM_STATE_RUNNING; timer_primary_output_config(TIMER0, ENABLE); return BSP_TIM_OK; }
static unsigned BSP_ADC_Init(void) { return BSP_ADC_OK; }
static unsigned BSP_ADC_VBusStart(void) { return BSP_ADC_OK; }
static void BSP_ADC_VBusGetDiagnostics(uint32_t *stat, uint32_t *ctl0, uint32_t *ctl1, uint8_t *busy)
{ *stat=0x18U; *ctl0=0U; *ctl1=0x81U; *busy=1U; }
static unsigned BSP_ADC_VBusPoll(uint16_t *out)
{
    *out=vbus_raw;
    if (timer_gate && vbus_fault_on_gate) {
        if (vbus_fault_on_gate == 1U) { *out=0U; return BSP_ADC_OK; }
        return vbus_fault_on_gate == 2U ? BSP_ADC_BUSY : BSP_ADC_ERROR;
    }
    return vbus_status;
}
static uint32_t BSP_ADC_VBusRawToMillivolt(uint16_t raw_value, uint32_t ref, uint32_t top, uint32_t bottom)
{ (void)raw_value; (void)ref; (void)top; (void)bottom; return vbus_mv; }
static void timer_enable(uint32_t timer) { (void)timer; }
static void timer_event_software_generate(uint32_t timer, unsigned src)
{
    (void)timer; (void)src;
    memcpy(plant_duties, duties, sizeof duties);
    if (timer_gate) {
        ++updates_with_gate;
        /* Recorded board sample is replayed if the actual CCR writer forces
         * an update with the bridge enabled. This tests that software hazard;
         * it is not an analogue model proving why the ADC read this value. */
        if (replay_startup) replay_pending=1U;
    }
}
#include "timer_write.inc"
#include "../../BSP/bsp_motor_safety.c"
#include "../../APP/motor_selftest.c"
#include "L3_Hal/foc_platform_api.h"
#define FOC_PLATFORM_VREF_MV 3300UL
#define FOC_PLATFORM_VBUS_RTOP_OHM 200000UL
#define FOC_PLATFORM_VBUS_RBOTTOM_OHM 20000UL
static float s_vbus_latest;
static uint8_t s_vbus_valid;
static uint32_t s_vbus_cycle;
#include "platform_safety.inc"
static void delay_1ms(uint32_t ms)
{
    while (ms--) {
        unsigned n;
        ++elapsed_ms;
        for (n=0; n<20U; ++n) {
            mock_dwt.CYCCNT += 6000U;
            if (!adc_present) continue;
            if (require_low_start && timer_gate) {
                if (plant_duties[0] == 0U && plant_duties[1] == 0U && plant_duties[2] == 0U)
                    ++low_start_samples;
                else assert(low_start_samples >= 40U);
            }
            if (plant_enabled && timer_gate) {
                const uint16_t *applied = plant_preload ? plant_duties : duties;
                float mean = (applied[0] + applied[1] + applied[2]) / 3000.0f;
                float va = ((float)applied[2] / 1000.0f - mean) * 14.8f;
                float vb = ((float)applied[1] / 1000.0f - mean) * 14.8f;
                float decay = expf(-0.00005f * plant_resistance / plant_inductance);
                ia = ia * decay + va / plant_resistance * (1.0f-decay);
                ib = ib * decay + vb / plant_resistance * (1.0f-decay);
                raw.IU = (uint16_t)(2048.0f - ia / BSP_ADC_CURRENT_A_PER_COUNT);
                raw.IV = (uint16_t)(2048.0f - ib / BSP_ADC_CURRENT_A_PER_COUNT);
                if (fabsf(ia) > peak_seen) peak_seen = fabsf(ia);
                if (fabsf(ib) > peak_seen) peak_seen = fabsf(ib);
                if (fabsf(ia+ib) > peak_seen) peak_seen = fabsf(ia+ib);
            } else if (plant_enabled) { ia=ib=0; raw.IU=raw.IV=2048; }
            ++zero_samples;
            /* CCR writes become active at the next update event, not inside
             * the ADC ISR which observes the current from the preceding duty. */
            memcpy(plant_duties, duties, sizeof duties);
            if (inject_low_peak && timer_gate) {
                raw.IU=inject_low_peak == 2U ? 1496U : 150U;
                raw.IV=inject_low_peak == 2U ? 2056U : 1857U;
            }
            BSP_MotorSafety_OnSample(raw.IU, raw.IV);
        }
    }
}
int main(int argc, char **argv)
{
    assert(argc == 2);
    BSP_MotorSafety_Init();
    if (!strcmp(argv[1], "startup-vbus-rail") ||
        !strcmp(argv[1], "startup-vbus-timeout") ||
        !strcmp(argv[1], "startup-vbus-error")) {
        vbus_fault_on_gate = !strcmp(argv[1], "startup-vbus-rail") ? 1U :
                            !strcmp(argv[1], "startup-vbus-timeout") ? 2U : 3U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_ERROR);
        assert(!timer_gate && gate_starts == 1U && BSP_MotorSafety_Fault() == 12U);
        {
            Motor_SelfTestWaitDiagnostics diag;
            Motor_SelfTestGetWaitDiagnostics(&diag);
            assert(diag.last_good_raw == 1670U && diag.last_good_mv == 14800U);
            assert(diag.adc_stat == 0x18U && diag.adc_ctl1 == 0x81U && diag.adc_busy);
            if (vbus_fault_on_gate == 1U) {
                assert(diag.reason == MOTOR_SELFTEST_WAIT_VBUS_RAIL && diag.raw == 0U);
                assert(diag.status == BSP_ADC_OK && diag.wait_ms == 0U);
            } else if (vbus_fault_on_gate == 2U) {
                assert(diag.reason == MOTOR_SELFTEST_WAIT_VBUS_TIMEOUT && diag.wait_ms == 11U);
                assert(diag.status == BSP_ADC_BUSY);
            } else {
                assert(diag.reason == MOTOR_SELFTEST_WAIT_VBUS_ERROR && diag.status == BSP_ADC_ERROR);
            }
        }
        printf("REPRO: code=12 cause=%s time_ms=%u\n", argv[1], elapsed_ms);
        return 0;
    }
    if (!strcmp(argv[1], "startup-debug")) {
        /* Replay the latest board spike throughout startup, not a guessed RL
         * transient. The bypass must traverse all six pulses without code=8. */
        BSP_MotorSafety_StartupCurrent current;
        inject_low_peak=2U; raw.IU=2046U; raw.IV=2046U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_OK);
        assert(!timer_gate && gate_starts == 6U && !BSP_MotorSafety_Fault());
        BSP_MotorSafety_GetStartupCurrent(&current);
        assert(current.peak_ma > 7300U && current.over_trip_samples > 100U);
        BSP_MotorSafety_Mode(1U);
        BSP_MotorSafety_SetDuty3(550U,500U,600U);
        assert(duties[0] == 550U && duties[1] == 500U && duties[2] == 600U);
        timer_gate=1U;
        BSP_MotorSafety_OnSample(800U,2046U);
        assert(timer_gate && !BSP_MotorSafety_Fault());
        BSP_MotorSafety_Mode(0U);
        BSP_MotorSafety_OnSample(800U,2046U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 8U);
        puts("PASS: temporary startup bypass traverses six beeps and full alignment duty; runtime peak trip resumes");
        return 0;
    }
    if (!strcmp(argv[1], "stopped-trace")) {
        BSP_MotorSafety_Trace trace;
        unsigned n;
        raw.IU=2046U; raw.IV=2047U;
        assert(BSP_MotorSafety_CalibrateZero());
        BSP_MotorSafety_TraceEnable(1U);
        delay_1ms(1U);
        BSP_MotorSafety_Mode(BSP_MOTOR_SAFETY_PRECHARGE);
        BSP_MotorSafety_SetDuty3(0U,0U,0U);
        assert(BSP_TIM_PWM_Start(&htim0) == BSP_TIM_OK);
        mock_dwt.CYCCNT += 6000U;
        BSP_MotorSafety_OnSample(1086U,1599U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 8U);
        for (n=0; n<20U; ++n) {
            mock_dwt.CYCCNT += 6000U;
            BSP_MotorSafety_OnSample((uint16_t)(2000U+n),2047U);
        }
        BSP_MotorSafety_GetTrace(&trace);
        assert(trace.before_count == 8U && trace.after_count == 16U);
        assert(trace.before[(trace.before_head+7U)%8U].raw_u == 1086U);
        assert(trace.before[(trace.before_head+7U)%8U].gate == 1U);
        assert(trace.before[(trace.before_head+7U)%8U].upper == 0U);
        assert(trace.before[(trace.before_head+7U)%8U].lower == 7U);
        for (n=0; n<16U; ++n) {
            assert(trace.after[n].raw_u == 2000U+n && trace.after[n].gate == 0U);
            assert(trace.after[n].upper == 0U && trace.after[n].lower == 0U);
        }
        assert(gate_starts == 1U && BSP_MotorSafety_Fault() == 8U);
        assert(s_trip_sample.raw_u == 1086U);
        puts("PASS: replayed fault stays latched; pre-trip history freezes and 16 gate-OFF samples record without re-arming");
        return 0;
    }
    if (!strcmp(argv[1], "startup-low-first")) {
        require_low_start=1U; plant_enabled=1U; plant_preload=1U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_OK);
        assert(gate_starts == 6U && !timer_gate && !updates_with_gate);
        puts("PASS: each beep starts with all upper switches off and observes 40 low-side samples before PWM excitation");
        return 0;
    }
    if (!strcmp(argv[1], "startup-low-overcurrent")) {
        inject_low_peak=1U; raw.IU=2046U; raw.IV=2047U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_ERROR);
        assert(!timer_gate && gate_starts == 1U && BSP_MotorSafety_Fault() == 8U);
        assert(duties[0] == 0U && duties[1] == 0U && duties[2] == 0U);
        assert(s_trip_sample.mode == 2U && s_trip_sample.raw_u == 150U);
        puts("PASS: recorded overcurrent during low-side preparation shuts down before any upper-side PWM");
        return 0;
    }
    if (!strcmp(argv[1], "startup-low-adc-lost")) {
        drop_adc_on_gate=1U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_ERROR);
        assert(!timer_gate && gate_starts == 1U && BSP_MotorSafety_Fault() == 1U);
        assert(duties[0] == 0U && duties[1] == 0U && duties[2] == 0U);
        puts("PASS: ADC loss during low-side preparation aborts before upper-side PWM");
        return 0;
    }
    if (!strcmp(argv[1], "startup-resync-trace")) {
        replay_startup=1U; raw.IU=2046U; raw.IV=2047U;
        {
            unsigned result=Motor_HalfBridgeSelfTest();
            BSP_MotorSafety_TripSample trip;
            printf("startup: result=%u fault=%u forced_updates_with_gate=%u\n",
                   result, BSP_MotorSafety_Fault(), updates_with_gate);
            if (BSP_MotorSafety_GetTripSample(&trip))
                printf("replayed: raw_uv=%u/%u shadow_ch=%u/%u/%u scale=%u mode=%u gate=%u\n",
                       trip.raw_u,trip.raw_v,trip.shadow_duty[0],trip.shadow_duty[1],
                       trip.shadow_duty[2],trip.scale_permille,trip.mode,trip.gate_enabled);
            fflush(stdout);
            assert(result == MOTOR_SELFTEST_OK && updates_with_gate == 0U);
        }
        puts("PASS: actual self-test and CCR writer never force an update with the bridge enabled");
        return 0;
    }
    if (!strcmp(argv[1], "platform-gate")) {
        FOC_Platform_PWMStart();
        assert(!timer_gate && BSP_MotorSafety_Fault() == 1U);
        assert(BSP_MotorSafety_CalibrateZero());
        BSP_MotorSafety_Reset();
        FOC_Platform_PWMSetDutyCycleTripleFloat(0.2f,0.4f,0.6f);
        FOC_Platform_PWMStart();
        assert(timer_gate && duties[0] == 600U && duties[1] == 400U && duties[2] == 200U);
        FOC_Platform_PWMDisable(); assert(!timer_gate);
        FOC_Platform_PWMStart(); assert(timer_gate);
        FOC_Platform_SafetyTrip(8U); assert(!timer_gate);
        FOC_Platform_PWMStart(); assert(!timer_gate);
        htim0.State=BSP_TIM_STATE_READY;
        FOC_Platform_PWMStart(); assert(!timer_gate);
        puts("PASS: actual platform adapter preserves phase mapping and refuses gate enable in both states after fault");
        return 0;
    }
    if (!strcmp(argv[1], "platform-vbus-cache")) {
        float value;
        assert(FOC_Platform_ReadVbusVoltage(&value) && value == 14.8f);
        vbus_status=BSP_ADC_BUSY; mock_dwt.CYCCNT += 120000U;
        assert(FOC_Platform_ReadVbusVoltage(&value));
        mock_dwt.CYCCNT += 1200000U;
        assert(!FOC_Platform_ReadVbusVoltage(&value));
        vbus_status=BSP_ADC_OK; vbus_mv=16000U;
        assert(FOC_Platform_ReadVbusVoltage(&value) && value == 16.0f);
        vbus_status=BSP_ADC_ERROR;
        assert(!FOC_Platform_ReadVbusVoltage(&value));
        puts("PASS: actual VBUS adapter tolerates fresh BUSY cache, expires stale cache and rejects ADC error");
        return 0;
    }
    if (!strcmp(argv[1], "sound-vbus-over")) {
        vbus_mv=20000U; plant_enabled=1U;
        assert(Motor_HalfBridgeSelfTest() == MOTOR_SELFTEST_ERROR && !timer_gate && gate_starts == 0U);
        assert(BSP_MotorSafety_Fault() == 11U);
        puts("PASS: overvoltage prevents the first sound pulse"); return 0;
    }
    if (!strcmp(argv[1], "sound") || !strcmp(argv[1], "sound-preload-low-L")) {
        plant_enabled=1U;
        if (!strcmp(argv[1], "sound-preload-low-L")) {
            plant_preload=1U; plant_inductance=0.000001f; plant_resistance=0.001f;
        }
        {
            unsigned result = Motor_HalfBridgeSelfTest();
            printf("sound result=%u fault=%u peak=%.3f A starts=%u time=%u ms\n",
                result, BSP_MotorSafety_Fault(), peak_seen, gate_starts, elapsed_ms);
            fflush(stdout);
            assert(result == MOTOR_SELFTEST_OK);
        }
        assert(gate_starts == 6U && !timer_gate);
        assert(!s_trace_enabled);
        assert(updates_with_gate == 0U && htim0.State == BSP_TIM_STATE_RUNNING);
        assert(elapsed_ms == 202U + 6U * (MOTOR_SELFTEST_PRECHARGE_MS+240U+120U) + 3U*500U);
        assert(peak_seen < FOC_CALIB_CURRENT_TRIP_A && watchdog_feeds > 3000U);
        printf("PASS: six sound pulses, timing=%u ms, limited synthetic peak=%.3f A, gate off\n", elapsed_ms, peak_seen);
        return 0;
    }
    if (!strcmp(argv[1], "zero-lost")) {
        adc_present=0U;
        assert(!BSP_MotorSafety_CalibrateZero());
        assert(BSP_MotorSafety_Fault() == 1U && !timer_gate);
        BSP_MotorSafety_Reset();
        assert(!BSP_MotorSafety_Ready() && BSP_MotorSafety_Fault() == 1U);
        puts("PASS: zero calibration rejects absent ADC samples"); return 0;
    }
    if (!strcmp(argv[1], "zero-offset")) {
        raw.IU=2200U;
        assert(!BSP_MotorSafety_CalibrateZero());
        assert(BSP_MotorSafety_Fault() == 1U);
        puts("PASS: suspicious current zero offset inhibits energizing"); return 0;
    }
    assert(BSP_MotorSafety_CalibrateZero());
    if (!strcmp(argv[1], "neutral-no-windup")) {
        BSP_MotorSafety_Mode(1U); assert(BSP_TIM_PWM_Start(&htim0) == BSP_TIM_OK);
        BSP_MotorSafety_SetDuty3(500U,500U,500U);
        delay_1ms(100U);
        assert(s_scale == 0.0f && !BSP_MotorSafety_Fault());
        BSP_MotorSafety_SetDuty3(550U,500U,500U);
        delay_1ms(10U);
        assert(s_scale > 0.0f && s_scale < 0.021f);
        BSP_MotorSafety_EmergencyOff(); BSP_MotorSafety_Mode(1U);
        assert(s_scale == 0.0f);
        puts("PASS: neutral does not wind up calibration amplitude, recovery is bounded and restart begins at zero");
    } else if (!strcmp(argv[1], "peak")) {
        BSP_MotorSafety_TripSample trip;
        timer_gate=1U;
        BSP_MotorSafety_OnSample(800U, 2048U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 8U);
        assert(BSP_MotorSafety_GetTripSample(&trip));
        assert(trip.raw_u == 800U && trip.raw_v == 2048U && trip.zero_u == 2048U);
        assert(trip.phase_ma[0] > 15000 && trip.gate_enabled && !trip.mode);
        BSP_MotorSafety_OnSample(2048U,2048U);
        assert(BSP_MotorSafety_GetTripSample(&trip) && trip.raw_u == 800U);
        BSP_MotorSafety_Trip(9U);
        assert(BSP_MotorSafety_Fault() == 8U);
        puts("PASS: measured phase peak shuts gate and preserves first fault");
    } else if (!strcmp(argv[1], "calibration-peak")) {
        BSP_MotorSafety_Mode(1U); timer_gate=1U;
        BSP_MotorSafety_OnSample(1790U,2048U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 8U);
        puts("PASS: calibration uses 3 A trip instead of runtime 15 A");
    } else if (!strcmp(argv[1], "rail")) {
        timer_gate=1U;
        BSP_MotorSafety_OnSample(4095U,2048U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 1U);
        puts("PASS: ADC rail inhibits output before core callback");
    } else if (!strcmp(argv[1], "stale")) {
        timer_gate=1U; BSP_MotorSafety_Tick(1U);
        mock_dwt.CYCCNT += 120000U;
        BSP_MotorSafety_Tick(1U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 9U);
        puts("PASS: independent tick stops output when ADC callbacks disappear");
    } else if (!strcmp(argv[1], "heartbeat")) {
        timer_gate=1U; BSP_MotorSafety_Tick(1U);
        delay_1ms(4U); BSP_MotorSafety_Tick(1U);
        assert(!timer_gate && BSP_MotorSafety_Fault() == 9U);
        puts("PASS: ADC still active but control heartbeat missing stops output");
    } else assert(0);
    return 0;
}


