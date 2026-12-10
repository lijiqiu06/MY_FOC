/* Diagnostic only: run the real FOC app with simulated platform inputs.
 * This tests startup/fault behavior, not physical motor torque or MCU timing.
 * Including foc_app.c exposes its private state to this standalone probe.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "L3_Hal/foc_math_transforms.h"
#include "L2_Core/Control/foc_ctrl_outer_loop.h"
#include "L2_Core/Control/foc_ctrl_cfg.h"
#include "L2_Core/Control/foc_ctrl_current_loop.h"
#include "L2_Core/Control/foc_ctrl_actuation.h"
#include "../../FOC_Core/src/L1_Orchestration/foc_app.c"

static FOC_Platform_IsrCallback_t pwm_cb, tick_cb;
static int enabled, pwm_started, follows_field, encoder_ok = 1, runtime;
static float mechanical_angle = 1.0f;
static float duty_a, duty_b, duty_c;
static unsigned duty_writes;
static unsigned simulated_moves;
static uint32_t simulated_cycles;
static unsigned speed_reports;
static char last_speed_report[FOC_OUTPUT_FRAME_MAX_LEN];
static unsigned drive_reports;
static char last_drive_report[320];
static unsigned diag_preempt_at_barrier;
static float max_applied_ud;
static float max_electrical_angle;
static float previous_electrical_angle;

void FOC_Platform_RuntimeInit(void) {}
void FOC_Platform_SetPwmUpdateCallback(FOC_Platform_IsrCallback_t cb) { pwm_cb = cb; }
void FOC_Platform_ControlTickSourceInit(void) {}
void FOC_Platform_SetControlTickCallback(FOC_Platform_IsrCallback_t cb) { tick_cb = cb; }
void FOC_Platform_StartControlTickSource(void) {}
void FOC_Platform_SetControlInterruptsEnabled(uint8_t on) { enabled = on; }
void FOC_Platform_MemoryBarrier(void)
{
    if ((diag_preempt_at_barrier != 0U) && (--diag_preempt_at_barrier == 0U))
        pwm_cb();
}
void FOC_Platform_IndicatorInit(void) {}
void FOC_Platform_SetIndicator(uint8_t index, uint8_t on) { (void)index; (void)on; }
void FOC_Platform_CommInit(void) {}
uint16_t FOC_Platform_CommSource_ReadFrame(FOC_Platform_CommSourceId_t id,
                                         uint8_t *buf, uint16_t len)
{ (void)id; (void)buf; (void)len; return 0; }
void FOC_Platform_WriteDebugText(const char *str)
{
    if (strncmp(str, "[DEBUG-speed-limit]", 19U) == 0) {
        drive_reports++;
        snprintf(last_drive_report, sizeof(last_drive_report), "%s", str);
    }
    if (strncmp(str, "speed: ", 7U) == 0) {
        speed_reports++;
        snprintf(last_speed_report, sizeof(last_speed_report), "%s", str);
    }
    fputs(str, stdout);
}
void FOC_Platform_WriteDebugFast(const char *str) { fputs(str, stdout); }
void FOC_Platform_WriteStatusByte(uint8_t code) { (void)code; }
void FOC_Platform_SensorInputInit(void) {}
void FOC_Platform_SetSensorSampleOffsetPercent(float offset) { (void)offset; }
uint8_t FOC_Platform_ReadPhaseCurrent(float *a, float *b, float *c)
{
    if (a) *a = 0.0f;
    if (b) *b = 0.0f;
    if (c) *c = 0.0f;
    return 1U;
}
uint8_t FOC_Platform_ReadMechanicalAngleRad(float *angle)
{
    *angle = mechanical_angle;
    return (uint8_t)encoder_ok;
}
uint8_t FOC_Platform_ReadVbusVoltage(float *voltage) { *voltage = 14.8f; return 1U; }
void FOC_Platform_PWMInit(void) {}
void FOC_Platform_PWMStart(void) { pwm_started = 1; }
void FOC_Platform_PWMDisable(void) { pwm_started = 0; }
void FOC_Platform_PWMSetDutyCycleTripleFloat(float a, float b, float c)
{ duty_a = a; duty_b = b; duty_c = c; duty_writes++; }
void FOC_Platform_EnableCycleCounter(void) {}
uint32_t FOC_Platform_ReadCycleCounter(void) { return simulated_cycles; }
void FOC_Platform_WaitMs(uint32_t ms)
{
    (void)ms;
    if (fabsf(motor.applied_output.ud) > max_applied_ud)
        max_applied_ud = fabsf(motor.applied_output.ud);
    if (motor.applied_output.electrical_angle_rad > max_electrical_angle)
        max_electrical_angle = motor.applied_output.electrical_angle_rad;
    /* Idealized calibration response only. No torque model is assumed. */
    if (follows_field && !runtime && pwm_started && motor.applied_output.valid &&
        fabsf(motor.applied_output.ud) > 0.01f)
    {
        mechanical_angle = Math_WrapRad(mechanical_angle +
            Math_WrapRadDelta(motor.applied_output.electrical_angle_rad - previous_electrical_angle) / 7.0f);
        previous_electrical_angle = motor.applied_output.electrical_angle_rad;
        simulated_moves++;
    }
}

static void run_ms(unsigned count)
{
    unsigned i, j;
    for (i = 0; i < count; i++) {
        if (enabled && tick_cb) tick_cb();
        for (j = 0; j < FOC_PWM_FREQ_KHZ; j++)
            if (enabled && pwm_cb) pwm_cb();
        FOC_App_Loop();
    }
}

/* Exercise the public speed-loop path, including the real PID and output clamp.
 * Zero reference keeps the ramp neutral; feedback sets the desired error.
 */
static void speed_integral_step(foc_pid_t *pid, float error, float *output)
{
    foc_outer_loop_private_t state = {0};
    foc_control_runtime_t ctrl = {0};
    foc_active_source_state_t active = {0};
    foc_control_cfg_t cfg = {0};
    foc_motor_params_t params = {0};
    params.direction = 1;
    active.mech_speed_rad_s = -error;
    FOC_SpeedOuterLoopStep(&state, pid, &ctrl, &active, &cfg, &params,
                          FOC_CONTROL_REGION_FULL, 0.0f, 0.001f);
    *output = ctrl.iq_target;
}

static int check_speed_integral(const char *name, float initial, float error,
                               float expected_integral, float expected_output)
{
    foc_pid_t pid = {0};
    float output;
    pid.kp = 0.2f;
    pid.ki = 1.0f;
    pid.integral = initial;
    pid.integral_limit = 10.0f;
    pid.out_min = -3.0f;
    pid.out_max = 3.0f;
    speed_integral_step(&pid, error, &output);
    if (fabsf(pid.integral - expected_integral) > 1e-6f ||
        fabsf(output - expected_output) > 1e-6f) {
        printf("FAIL: %s integral=%.6f expected=%.6f output=%.6f expected=%.6f\n",
               name, pid.integral, expected_integral, output, expected_output);
        return 1;
    }
    return 0;
}

static int run_speed_antiwindup(void)
{
    int failures = 0;
    int sign, i;
    failures += check_speed_integral("positive saturation: hold", 4.0f, 1.0f, 4.0f, 3.0f);
    failures += check_speed_integral("positive saturation: unwind", 4.0f, -1.0f, 3.999f, 3.0f);
    failures += check_speed_integral("negative saturation: hold", -4.0f, -1.0f, -4.0f, -3.0f);
    failures += check_speed_integral("negative saturation: unwind", -4.0f, 1.0f, -3.999f, -3.0f);
    failures += check_speed_integral("negative saturation: zero error", -4.0f, 0.0f, -4.0f, -3.0f);
    failures += check_speed_integral("unsaturated: positive error", 0.0f, 1.0f, 0.001f, 0.2f);
    failures += check_speed_integral("unsaturated: negative error", 0.0f, -1.0f, -0.001f, -0.2f);
    failures += check_speed_integral("upper boundary", 3.0f, 0.0f, 3.0f, 3.0f);
    failures += check_speed_integral("lower boundary", -3.0f, 0.0f, -3.0f, -3.0f);
    for (sign = -1; sign <= 1; sign += 2) {
        foc_pid_t pid = {0};
        float output = 0.0f;
        pid.kp = 0.2f;
        pid.ki = 1.0f;
        pid.integral = (float)sign * 4.0f;
        pid.integral_limit = 10.0f;
        pid.out_min = -3.0f;
        pid.out_max = 3.0f;
        for (i = 0; i < 1200; ++i)
            speed_integral_step(&pid, -(float)sign, &output);
        if (fabsf(output) >= 3.0f || (float)sign * pid.integral >= 4.0f) {
            printf("FAIL: saturation recovery sign=%d integral=%.6f output=%.6f\n",
                   sign, pid.integral, output);
            failures++;
        }
        /* Disabling Ki retains the proportional-only saturated output. */
        pid.kp = 4.0f;
        pid.ki = 0.0f;
        pid.integral = (float)sign * 4.0f;
        speed_integral_step(&pid, (float)sign, &output);
        if (output != (float)sign * 3.0f || pid.integral != (float)sign * 4.0f)
            failures++;
    }
    if (failures) return 2;
    puts("PASS: speed-loop positive/negative saturation hold, unwind, recovery, boundaries and Ki=0");
    return 0;
}

int main(int argc, char **argv)
{
    int fault_encoder;
    setvbuf(stdout, NULL, _IONBF, 0);
    assert(argc == 2 || argc == 3);
    if (strcmp(argv[1], "stationary") && strcmp(argv[1], "following") &&
        strcmp(argv[1], "encoder-fault") && strcmp(argv[1], "preemption") &&
        strcmp(argv[1], "speed-report") && strcmp(argv[1], "drive-report") &&
        strcmp(argv[1], "speed-antiwindup")) {
        puts("FAIL: unsupported scenario for the restored version");
        return 2;
    }
    if (strcmp(argv[1], "speed-antiwindup") == 0)
        return run_speed_antiwindup();
    follows_field = strcmp(argv[1], "stationary") != 0;
    fault_encoder = strcmp(argv[1], "encoder-fault") == 0;
    printf("scenario=%s align_voltage=%.3f V speed_target=%.1f rad/s\n", argv[1],
           FOC_CALIB_ALIGN_VOLTAGE_V,
           COMMAND_MANAGER_DEFAULT_SPEED_ONLY_RAD_S);
    FOC_App_Init();
    assert(motor.speed_pid.out_min == -3.0f && motor.speed_pid.out_max == 3.0f);
    assert(motor.speed_pid.ki == 0.0f);
    printf("RESTORE: Iq=[%.1f,%.1f] A speed_Ki=%.2f\n",
           motor.speed_pid.out_min, motor.speed_pid.out_max, motor.speed_pid.ki);
    assert(motor.flux_current_pid.kp == motor.torque_current_pid.kp);
    assert(motor.flux_current_pid.ki == motor.torque_current_pid.ki);
    assert(motor.flux_current_pid.out_min == motor.torque_current_pid.out_min);
    assert(motor.flux_current_pid.out_max == motor.torque_current_pid.out_max);
    printf("platform: started=%d moves=%u peak_ud=%.4f max_elec=%.4f final_angle=%.4f\n", pwm_started,
           simulated_moves, max_applied_ud, max_electrical_angle, mechanical_angle);
    runtime = 1;
    FOC_App_Start();
    if (strcmp(argv[1], "drive-report") == 0) {
        const uint32_t period = FOC_PLATFORM_BASE_CLOCK_KHZ * 1000U;
        char expected_limit[100];
        run_ms(1);
        motor.ctrl_ref.ramped_speed_rad_s = 500.0f;
        motor.ctrl_ref.iq_target = 3.0f;
        motor.ctrl.iq_measured = 2.5f;
        motor.ctrl.id_measured = -1.25f;
        motor.ctrl.ialpha = -1.25f;
        motor.ctrl.ibeta = 2.5f;
        motor.ctrl.electrical_angle_rad = 0.0f;
        motor.ctrl.uq = 12.0f;
        motor.applied_output.uq = 7.18f;
        motor.sensor.vbus.filtered = 14.8f;
        simulated_cycles = period;
        FOC_App_Loop();
        assert(drive_reports == 1U);
        assert(strstr(last_drive_report, "ref_mrad_s=500000") != NULL);
        assert(strstr(last_drive_report, "iq_ref_mA=3000 iq_mA=2500 id_mA=-1250") != NULL);
        snprintf(expected_limit, sizeof(expected_limit),
                 "iq_limit_mA=%ld uq_cmd_mV=12000 uq_applied_mV=7180",
                 (long)(motor.speed_pid.out_max * 1000.0f + 0.5f));
        assert(strstr(last_drive_report, expected_limit) != NULL);
        FOC_App_Loop();
        assert(drive_reports == 1U);
        motor.ctrl_ref_ready = 1U;
        diag_preempt_at_barrier = 2U; /* Real PWM update after copying fast fields. */
        simulated_cycles += period;
        FOC_App_Loop();
        assert(drive_reports == 2U);
        assert(strstr(last_drive_report, "iq_ref_mA=3000 iq_mA=0 id_mA=0") != NULL);
        motor.state.system_fault = 1U;
        motor.state.last_fault_code = FOC_FAULT_SENSOR_ENCODER_INVALID;
        simulated_cycles += period;
        FOC_App_Loop();
        assert(drive_reports == 2U); /* Do not report stale current after a fault. */
        puts("PASS: saturation/Id telemetry, PWM preemption consistency, pacing and fault freshness");
        return 0;
    }
    if (strcmp(argv[1], "speed-report") == 0) {
        const uint32_t period = FOC_PLATFORM_BASE_CLOCK_KHZ * 1000U;
        run_ms(1);
        assert(motor.state.current_loop_ready != 0U);
        motor.sensor.mech_speed_rad_s = 123.45f;
        simulated_cycles = period - 1U;
        FOC_App_Loop();
        assert(speed_reports == 0U);
        simulated_cycles++;
        FOC_App_Loop();
        assert(speed_reports == 1U);
        assert(strstr(last_speed_report, "123.45 rad/s (1178.9 rpm)") != NULL);
        assert(strstr(last_speed_report, "500.00") == NULL);
        FOC_App_Loop();
        assert(speed_reports == 1U);
        motor.sensor.mech_speed_rad_s = -0.25f;
        simulated_cycles += period;
        FOC_App_Loop();
        assert(strstr(last_speed_report, "-0.25 rad/s (-2.4 rpm)") != NULL);
        motor.state.last_fault_code = FOC_FAULT_SENSOR_ENCODER_INVALID;
        FOC_ControlExecutor_OnCycleResult(&motor, FOC_CYCLE_FAULT_SENSOR);
        simulated_cycles += period;
        FOC_App_Loop();
        assert(strstr(last_speed_report, "unavailable, run=0, fault=2") != NULL);
        assert(strstr(last_speed_report, "-0.25") == NULL);
        s_speed_report_cycle = UINT32_MAX - 100U;
        simulated_cycles = s_speed_report_cycle + period;
        FOC_App_Loop();
        assert(speed_reports == 4U);
        puts("PASS: measured speed units/sign, one-second pacing, fault freshness and counter wrap");
        return 0;
    }
    if (strcmp(argv[1], "preemption") == 0) {
        float computed_iq;
        run_ms(1); /* Acquire the encoder source; the published target is zero. */
        assert(motor.active_source_state.valid != 0U);
        FOC_ControlExecutor_OnCycleResult(&motor,
            FOC_ControlExecutor_RunCycle(&motor, FOC_CONTROL_DT_SEC));
        computed_iq = motor.ctrl.iq_target;
        assert(computed_iq > 0.0f);
        pwm_cb(); /* ADC preempts after the outer loop, before publication. */
        FOC_ControlExecutor_PublishControlRef(&motor);
        printf("preemption: computed_iq=%.6f published_iq=%.6f\n",
               computed_iq, motor.ctrl_ref.iq_target);
        assert(fabsf(motor.ctrl_ref.iq_target - computed_iq) < 1e-7f);
        puts("PASS: PWM preemption preserves the newly computed speed-loop target");
        return 0;
    }
    run_ms(100);
    printf("running=%u fault=%u fault_code=%u direction=%d fail_mask=0x%04x "
           "iq_target=%.4f uq=%.4f duty=%.5f,%.5f,%.5f writes=%u\n",
           motor.state.system_running, motor.state.system_fault,
           motor.state.last_fault_code, motor.params.direction,
           motor.state.init_fail_mask, motor.ctrl.iq_target, motor.ctrl.uq,
           duty_a, duty_b, duty_c, duty_writes);
    if (!follows_field) {
        assert(motor.state.system_fault == 1);
        assert(motor.state.init_fail_mask & RUNTIME_INIT_CHECK_MOTOR);
        assert(motor.ctrl.uq == 0.0f);
        assert(duty_a == duty_b && duty_b == duty_c);
    } else {
        assert(motor.state.system_running == 1 && motor.state.system_fault == 0);
        assert(motor.ctrl.uq > 0.0f);
        assert(duty_a != duty_b || duty_b != duty_c);
    }
    if (fault_encoder) {
        motor.flux_current_pid.integral = -0.5f;
        motor.flux_current_pid.prev_error = 2.0f;
        encoder_ok = 0;
        run_ms(10);
        assert(motor.state.system_fault == 1);
        assert(motor.state.last_fault_code == FOC_FAULT_SENSOR_ENCODER_INVALID);
        assert(motor.ctrl.uq == 0.0f);
        assert(motor.ctrl.ud == 0.0f);
        assert(motor.flux_current_pid.integral == 0.0f);
        assert(motor.flux_current_pid.prev_error == 0.0f);
        motor.flux_current_pid.integral = -0.5f;
        FOC_Control_RebuildControlBasis(&motor);
        assert(motor.flux_current_pid.integral == 0.0f);
        assert(duty_a == duty_b && duty_b == duty_c);
        printf("encoder invalid -> fault latched, voltage output zero\n");
    }
    if (argc == 3 && strcmp(argv[2], "require-running") == 0 &&
        motor.state.system_running == 0U) {
        puts("FAIL: motor control did not start despite valid encoder and VBUS inputs");
        return 2;
    }
    puts("PASS: real startup/control/fault path matches scenario");
    return 0;
}

