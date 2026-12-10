/* Exercise the real current-loop branches with a distinct published target. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "LS_Config/foc_config.h"

#if TEST_CURRENT_MODE == 1
#undef FOC_CURRENT_SOFT_SWITCH_ENABLE
#define FOC_CURRENT_SOFT_SWITCH_ENABLE FOC_CFG_ENABLE
#elif TEST_CURRENT_MODE == 2
#undef FOC_CURRENT_LOOP_PID_ENABLE
#define FOC_CURRENT_LOOP_PID_ENABLE FOC_CFG_DISABLE
#endif

#include "../../FOC_Core/src/L2_Core/Control/foc_ctrl_current_loop.c"

static void check_step(foc_control_runtime_t *ctrl, foc_pid_t *pid,
                       foc_current_soft_switch_status_t *soft,
                       sensor_data_t *sensor, foc_motor_params_t *params,
                       float expected_uq)
{
    foc_pid_t flux_pid = *pid;
    ctrl->iq_target = 9.0f; /* Outer loop's next, as-yet unpublished target. */
    FOC_CurrentControlStep(ctrl, pid, &flux_pid, soft, sensor, params, 0.5f, 0.00005f);
    assert(fabsf(ctrl->uq - expected_uq) < 1e-6f);
    assert(ctrl->iq_target == 9.0f);
    assert(ctrl->ud == 0.0f); /* No d-axis error in this reference test. */
}

int main(void)
{
    foc_control_runtime_t ctrl = {0};
    foc_pid_t pid = {0};
    foc_current_soft_switch_status_t soft = {0};
    sensor_data_t sensor = {0};
    foc_motor_params_t params = {0};
    ctrl.max_phase_voltage = 12.0f;
    params.vbus_voltage = 14.8f;
    params.phase_resistance = 4.0f;
    sensor.adc_valid = 1;
    pid.kp = 2.0f;
    pid.out_min = -12.0f;
    pid.out_max = 12.0f;

#if TEST_CURRENT_MODE == 2
    check_step(&ctrl, &pid, &soft, &sensor, &params, 2.0f);
#elif TEST_CURRENT_MODE == 1
    soft.configured_mode = FOC_CURRENT_SOFT_SWITCH_MODE_CLOSED;
    check_step(&ctrl, &pid, &soft, &sensor, &params, 1.0f);
    soft.configured_mode = FOC_CURRENT_SOFT_SWITCH_MODE_OPEN;
    check_step(&ctrl, &pid, &soft, &sensor, &params, 2.0f);
    soft.enabled = 1;
    soft.configured_mode = FOC_CURRENT_SOFT_SWITCH_MODE_CLOSED;
    soft.blend_initialized = 0;
    soft.prev_active_mode = 0xFFU;
    check_step(&ctrl, &pid, &soft, &sensor, &params, 1.0f);
    soft.configured_mode = FOC_CURRENT_SOFT_SWITCH_MODE_OPEN;
    soft.blend_initialized = 0;
    check_step(&ctrl, &pid, &soft, &sensor, &params, 2.0f);
    soft.configured_mode = FOC_CURRENT_SOFT_SWITCH_MODE_AUTO;
    soft.auto_open_iq_a = 0.1f;
    soft.auto_closed_iq_a = 0.3f;
    soft.blend_initialized = 0;
    check_step(&ctrl, &pid, &soft, &sensor, &params, 1.0f);
#else
    check_step(&ctrl, &pid, &soft, &sensor, &params, 1.0f);
#endif
    printf("PASS: current reference mode %d consumes the published target without overwriting the outer loop\n", TEST_CURRENT_MODE);
    return 0;
}
