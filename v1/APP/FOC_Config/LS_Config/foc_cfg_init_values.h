#ifndef PROJECT_FOC_CFG_INIT_VALUES_OVERRIDE_H
#define PROJECT_FOC_CFG_INIT_VALUES_OVERRIDE_H

/* Load the upstream defaults, then override only board and motor values. */
#include "../../../FOC_Core/include/LS_Config/foc_cfg_init_values.h"

#undef FOC_PWM_FREQ_KHZ
#define FOC_PWM_FREQ_KHZ 20U

#undef FOC_SENSOR_SAMPLE_FREQ_KHZ
#define FOC_SENSOR_SAMPLE_FREQ_KHZ FOC_PWM_FREQ_KHZ

#undef FOC_SVPWM_DEADTIME_PERCENT_DEFAULT
#define FOC_SVPWM_DEADTIME_PERCENT_DEFAULT 1U

#undef FOC_CURRENT_LOOP_ISR_DIVIDER
#define FOC_CURRENT_LOOP_ISR_DIVIDER 1U

#undef FOC_CURRENT_LOOP_ISR_FREQ
#define FOC_CURRENT_LOOP_ISR_FREQ (FOC_PWM_FREQ_KHZ / FOC_CURRENT_LOOP_ISR_DIVIDER)

#undef FOC_CURRENT_LOOP_DT_SEC
#define FOC_CURRENT_LOOP_DT_SEC (1.0f / ((float)FOC_CURRENT_LOOP_ISR_FREQ * 1000.0f))

#undef FOC_CURRENT_LOOP_FREQ_HZ
#define FOC_CURRENT_LOOP_FREQ_HZ (FOC_CURRENT_LOOP_ISR_FREQ * 1000U)

#undef FOC_CURRENT_LOOP_ADC_AVG_COUNT
#define FOC_CURRENT_LOOP_ADC_AVG_COUNT \
    (FOC_SENSOR_SAMPLE_FREQ_KHZ * 1000U / FOC_CURRENT_LOOP_FREQ_HZ)

#undef FOC_MOTOR_INIT_POLE_PAIRS_DEFAULT
#define FOC_MOTOR_INIT_POLE_PAIRS_DEFAULT 7U

#undef FOC_MOTOR_INIT_VBUS_DEFAULT
#define FOC_MOTOR_INIT_VBUS_DEFAULT 14.8f

/* This placeholder also sets the speed-loop Iq target limit:
 *   Iq_target_max = max_phase_voltage / phase_resistance = 12 V / 4 ohm = 3 A.
 * It is NOT a measured motor resistance, a hard phase-current protection or
 * a guarantee that DC supply current stays below the bench's 3 A CC limit.
 * Replace the model with measured motor data when identification is available. */
#undef FOC_MOTOR_INIT_RESISTANCE_OHM
#define FOC_MOTOR_INIT_RESISTANCE_OHM 1.0f

/* Speed-only mode target in mechanical rad/s. This project-level override is
 * the setting to change; APP/MOTORCONFIG.h:SPEED_SET belongs to the old FOC. */
#undef COMMAND_MANAGER_DEFAULT_SPEED_ONLY_RAD_S
#define COMMAND_MANAGER_DEFAULT_SPEED_ONLY_RAD_S -700.0f

/* Fixed encoder feedback uses FULL, which shares the HIGH speed limit.
 * The reference ramp is configured separately below. */
#undef FOC_ACCEL_SPEED_LIMIT_HIGH_RAD_S
#define FOC_ACCEL_SPEED_LIMIT_HIGH_RAD_S 1000.0f

/* 加速度，单位 rad/s² */
#undef FOC_ACCEL_RAMP_RATE_HIGH_RAD_S2
#define FOC_ACCEL_RAMP_RATE_HIGH_RAD_S2 100.0f

#undef COMMAND_MANAGER_DEFAULT_PID_SPEED_KP
#define COMMAND_MANAGER_DEFAULT_PID_SPEED_KP 0.08f

#undef COMMAND_MANAGER_DEFAULT_PID_SPEED_KI
#define COMMAND_MANAGER_DEFAULT_PID_SPEED_KI 0.0f

#undef COMMAND_MANAGER_DEFAULT_PID_CURRENT_KP
#define COMMAND_MANAGER_DEFAULT_PID_CURRENT_KP 0.1f

#undef COMMAND_MANAGER_DEFAULT_PID_CURRENT_KI
#define COMMAND_MANAGER_DEFAULT_PID_CURRENT_KI 10.0f

#undef COMMAND_MANAGER_DEFAULT_CURRENT_SOFT_SWITCH_ENABLE
#define COMMAND_MANAGER_DEFAULT_CURRENT_SOFT_SWITCH_ENABLE FOC_CFG_DISABLE

/*
 * DRV8323首次调试时禁止上电自动运行。
 * 必须收到明确使能命令后才允许运转。
 */
#undef COMMAND_MANAGER_DEFAULT_MOTOR_ENABLE
#define COMMAND_MANAGER_DEFAULT_MOTOR_ENABLE FOC_CFG_ENABLE

/*
 * 上电默认速度先设置为0。
 */
#undef COMMAND_MANAGER_DEFAULT_SPEED_ONLY_RAD_S
#define COMMAND_MANAGER_DEFAULT_SPEED_ONLY_RAD_S 50.0f

#undef FOC_MOTOR_INIT_MAX_PHASE_VOLTAGE_DEFAULT
#define FOC_MOTOR_INIT_MAX_PHASE_VOLTAGE_DEFAULT 7.f

/* 上电标定/重新标定的 D 轴对齐电压，单位 V；不再随运行最大相电压成比例变化。 */
#undef FOC_CALIB_ALIGN_VOLTAGE_V
#define FOC_CALIB_ALIGN_VOLTAGE_V 0.5f

#endif /* PROJECT_FOC_CFG_INIT_VALUES_OVERRIDE_H */
