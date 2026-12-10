#ifndef MOTORCONFIG_H
#define MOTORCONFIG_H

#define _SQRT3 1.7320508075688772935f
#define _SQRT3_DIV_3 0.5773502691896257645f
#define _1_DIV_SQRT3 0.5773502691896257645f
#define _2_DIV_SQRT3 1.154700538379251529f
#define _PI 3.14159265358979323846f
#define _2PI 6.28318530717958647692f
#define _PI_DIV_2 1.5707963267948966192f
#define _PI_DIV_3 1.0471975511965977462f
#define _3PI_DIV_2 4.7123889803846898577f

#define MOTOR_POLE_PAIRS 7 // 电机极对数
#define MOTOR_VCC 14.8f     // 电机供电电压
#define PWM_ARR 1800
#define GET_ZERO_UQ 0.5f              // 获取零点时的q轴电压
#define ZERO_ALIGN_RAMP_STEP 0.03f    // 获取零点时电压上升斜率，单位V/ms
#define ZERO_ALIGN_HOLD_MS 50        // 获取零点时保持时间，单位ms
#define ZERO_ALIGN_RELEASE_STEP 0.04f // 获取零点后电压下降斜率，单位V/ms

#define CURRENT_IQ_PID_PARAM_KP 0.1f
#define CURRENT_IQ_PID_PARAM_KI 10.f
#define CURRENT_IQ_PID_PARAM_KD 0
#define CURRENT_IQ_PID_PARAM_MaxError 8 // 电流环最大误差，

#define CURRENT_ID_PID_PARAM_KP 1.f
#define CURRENT_ID_PID_PARAM_KI 0
#define CURRENT_ID_PID_PARAM_KD 0
#define CURRENT_ID_PID_PARAM_MaxError 8 // 电流环最大误差，

#define SPEED_PID_PARAM_KP 0.2f
#define SPEED_PID_PARAM_KI 0.f
#define SPEED_PID_PARAM_KD 0
#define SPEED_PID_PARAM_MaxError 1000 // 速度环最大误差，单位rad/s
#define SPEED_LOOP_UPDATE_TICK 1     // 速度环更新周期，单位ms

#define SPEED_SOFT_RAMP_STEP 0.5f
#define SOFT_START_IQ_LIMIT_MIN 0.5f
#define SOFT_START_IQ_LIMIT_MAX 5.f //3
#define SOFT_START_IQ_LIMIT_STEP 0.002f

#define POSITION_PID_PARAM_KP 0.5
#define POSITION_PID_PARAM_KI 0
#define POSITION_PID_PARAM_KD 0
#define POSITION_LOOP_UPDATE_TICK 1 // 位置环更新周期，单位ms

#define IQ_SET 1.f    // q轴电流目标值，单位A
#define ID_SET 0.0f   // d轴电流目标值，单位A
#define SPEED_SET -100.f // 目标速度，单位rad/s

#define CURRENT_OFFSET_SAMPLE_COUNT 256
#define CURRENT_UD_ENABLE 1

#endif
