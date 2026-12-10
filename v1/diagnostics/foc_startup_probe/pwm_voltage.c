/* Reconstruct phase voltages from real SVPWM duties; no motor model is used. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "L2_Core/Control/foc_ctrl_actuation.h"

static float duty_a, duty_b, duty_c;
void FOC_Platform_PWMInit(void) {}
void FOC_Platform_PWMStart(void) {}
void FOC_Platform_PWMDisable(void) {}
uint8_t FOC_Platform_SafetyFault(void) { return 0U; }
void FOC_Platform_SafetyTrip(uint8_t code) { (void)code; }
uint8_t FOC_Platform_ReadVbusVoltage(float *vbus) { *vbus = 14.8f; return 1U; }
uint8_t FOC_Platform_ReadPhaseCurrent(float *a, float *b, float *c)
{ *a = *b = *c = 0.0f; return 1U; }
void FOC_Platform_MemoryBarrier(void) {}
void FOC_Platform_WaitMs(uint32_t ms) { (void)ms; }
uint8_t FOC_Platform_ReadMechanicalAngleRad(float *angle) { *angle = 0.0f; return 1U; }
void FOC_Platform_PWMSetDutyCycleTripleFloat(float a, float b, float c)
{ duty_a = a; duty_b = b; duty_c = c; }

int main(void)
{
    foc_control_runtime_t ctrl;
    foc_motor_params_t params;
    svpwm_interp_state_t pwm;
    foc_applied_output_state_t applied;
    foc_alpha_beta_phase_t ab;
    float worst_gain_error = 0.0f;
    float worst_applied_error = 0.0f;
    float min_duty = 1.0f, max_duty = 0.0f;
    unsigned level, angle;
    memset(&ctrl, 0, sizeof(ctrl));
    memset(&params, 0, sizeof(params));
    memset(&pwm, 0, sizeof(pwm));
    params.vbus_voltage = 14.8f;
    ctrl.max_phase_voltage = 12.0f;
    for (level = 0; level < 2; level++) {
        for (angle = 0; angle < 360; angle++) {
            float mean, va, vb, vc, actual_alpha, actual_beta, error;
            ctrl.ud = 0.0f;
            ctrl.uq = level == 0 ? 1.0f : 12.0f;
            FOC_ControlApplyElectricalAngleRuntime(&ctrl, &pwm, &applied, &ab,
                                                  &params, angle * FOC_MATH_PI / 180.0f);
            mean = (duty_a + duty_b + duty_c) / 3.0f;
            va = (duty_a - mean) * params.vbus_voltage;
            vb = (duty_b - mean) * params.vbus_voltage;
            vc = (duty_c - mean) * params.vbus_voltage;
            actual_alpha = va;
            actual_beta = (vb - vc) / sqrtf(3.0f);
            error = sqrtf((actual_alpha - ab.alpha) * (actual_alpha - ab.alpha) +
                          (actual_beta - ab.beta) * (actual_beta - ab.beta));
            if (error > worst_applied_error) worst_applied_error = error;
            if (level == 0 && error > worst_gain_error) worst_gain_error = error;
            if (duty_a < min_duty) min_duty = duty_a;
            if (duty_b < min_duty) min_duty = duty_b;
            if (duty_c < min_duty) min_duty = duty_c;
            if (duty_a > max_duty) max_duty = duty_a;
            if (duty_b > max_duty) max_duty = duty_b;
            if (duty_c > max_duty) max_duty = duty_c;
        }
    }
    printf("PWM reconstruction: 1V gain_error=%.6fV applied_error=%.6fV duty=%.4f..%.4f\n",
           worst_gain_error, worst_applied_error, min_duty, max_duty);
    if (worst_gain_error > 0.01f || worst_applied_error > 0.05f ||
        min_duty < 1.0f - FOC_SVPWM_MAX_DUTY_CYCLE - 0.001f ||
        max_duty > FOC_SVPWM_MAX_DUTY_CYCLE + 0.001f) {
        puts("FAIL: physical PWM voltage differs from the commanded/applied vector or exceeds duty limits");
        return 2;
    }
    puts("PASS: actual PWM phase voltage matches applied dq voltage across all six sectors and duty limits");
    return 0;
}
