#ifndef MOTOR_SELFTEST_H
#define MOTOR_SELFTEST_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

typedef enum
{
    MOTOR_SELFTEST_OK = 0U,
    MOTOR_SELFTEST_ERROR
} Motor_SelfTestStatusTypeDef;

/* 固定高桥偏置：5% */
#define MOTOR_SELFTEST_BIAS_DUTY          50U

/* 音频调制范围：0%～10% */
#define MOTOR_SELFTEST_TONE_DUTY_LOW      0U
#define MOTOR_SELFTEST_TONE_DUTY_HIGH     100U

/*
 * 半周期1ms，对应约500Hz：
 *
 * 1 / (2 × 1ms) = 500Hz
 */
#define MOTOR_SELFTEST_HALF_PERIOD_MS     1U

/*
 * 每一声持续：
 *
 * 120 × 2 × 1ms = 240ms
 */
#define MOTOR_SELFTEST_TONE_CYCLES        120U

/* 同一组中两声之间的间隔 */
#define MOTOR_SELFTEST_BEEP_GAP_MS        120U

/* 不同测试组之间的间隔 */
#define MOTOR_SELFTEST_GROUP_GAP_MS       500U

/*
 * 执行三相半桥声音自检。
 *
 * 第一组响1声：
 *   A高桥调制、C高桥固定偏置、B低桥导通
 *
 * 第二组响2声：
 *   B高桥调制、A高桥固定偏置、C低桥导通
 *
 * 第三组响3声：
 *   C高桥调制、B高桥固定偏置、A低桥导通
 *
 * 执行完成后关闭全部MOS管，并恢复TIMER0的正常GPIO配置。
 */
Motor_SelfTestStatusTypeDef Motor_HalfBridgeSelfTest(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_SELFTEST_H */
