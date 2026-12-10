/* Real controller + a synthetic rotating-frame RL/BEMF plant.
 * This isolates d/q coupling; these are NOT identified parameters of the board
 * motor, and this test does not predict its attainable speed or ADC accuracy.
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "L2_Core/Control/foc_ctrl_current_loop.h"
#include "L3_Hal/foc_math_transforms.h"
#include "LS_Config/foc_config.h"

static int run_case(float omega, float iq_target)
{
    const float r = 0.01f, l = 0.00004f, flux = 0.00035f;
    const float dt = FOC_CURRENT_LOOP_DT_SEC;
    foc_control_runtime_t ctrl = {0};
    foc_pid_t q_pid = {0};
    foc_pid_t d_pid;
    sensor_data_t sensor = {0};
    foc_motor_params_t params = {0};
    float id = 0, iq = 0, angle = 0, id_sum = 0, iq_sum = 0;
    unsigned i, n = (unsigned)(3.0f / dt), samples = 0;
    q_pid.kp = COMMAND_MANAGER_DEFAULT_PID_CURRENT_KP;
    q_pid.ki = COMMAND_MANAGER_DEFAULT_PID_CURRENT_KI;
    q_pid.out_min = -12;
    q_pid.out_max = 12;
    d_pid = q_pid;
    ctrl.max_phase_voltage = 12;
    params.vbus_voltage = 14.8f;
    params.phase_resistance = 4;
    sensor.adc_valid = 1;
    for (i = 0; i < n; ++i) {
        float ud, uq, magnitude, did, diq;
        Math_InverseParkTransform(id, iq, angle, &ctrl.ialpha, &ctrl.ibeta);
        ctrl.electrical_angle_rad = angle;
        FOC_CurrentControlStep(&ctrl, &q_pid, &d_pid, 0, &sensor, &params, iq_target, dt);
        ud = ctrl.ud;
        uq = ctrl.uq;
        magnitude = hypotf(ud, uq);
        if (magnitude > 7.17f) { ud *= 7.17f / magnitude; uq *= 7.17f / magnitude; }
        did = (ud - r * id + omega * l * iq) / l;
        diq = (uq - r * iq - omega * (l * id + flux)) / l;
        id += dt * did;
        iq += dt * diq;
        angle = Math_WrapRad(angle + omega * dt);
        assert(isfinite(id) && isfinite(iq));
        if (i > n / 2U) { id_sum += id; iq_sum += iq; ++samples; }
    }
    id_sum /= samples;
    iq_sum /= samples;
    printf("omega_e=%.0f target_Iq=%.2f mean_Id=%.3f mean_Iq=%.3f Ud=%.3f Uq=%.3f\n",
           omega, iq_target, id_sum, iq_sum, ctrl.ud, ctrl.uq);
    return fabsf(id_sum) < 0.15f && fabsf(iq_sum - iq_target) < 0.15f;
}

int main(void)
{
    int passed;
    setvbuf(stdout, NULL, _IONBF, 0);
    passed = run_case(1900, 3);
    passed &= run_case(700, 1);
    passed &= run_case(-1900, -3);
    if (!passed) {
        puts("FAIL: real current controller leaves a large d-axis current under dq coupling");
        return 1;
    }
    puts("PASS: independent Id=0 regulation and Iq tracking under rotating-frame coupling");
    return 0;
}
