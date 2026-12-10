#ifndef BSP_TIM_H
#define BSP_TIM_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include "gd32f30x.h"
#include "gd32f30x_timer.h"

/*
 * 当前工程：
 *   SystemCoreClock = 120 MHz
 *   APB2            = 120 MHz
 *   TIMER0 clock    = 120 MHz
 *
 * 中心对齐模式：
 *   PWM频率 = TIMER_CLK / (2 * (PSC + 1) * (ARR + 1))
 *
 * 20 kHz:
 *   ARR = 120000000 / (2 * 20000) - 1 = 2999
 */
#define BSP_TIM_TIMER_CLOCK_HZ 120000000UL
#define BSP_TIM_PWM_FREQUENCY_HZ 20000UL
#define BSP_TIM_PWM_PERIOD_COUNTS \
    (BSP_TIM_TIMER_CLOCK_HZ / (2UL * BSP_TIM_PWM_FREQUENCY_HZ))
#define BSP_TIM_PWM_ARR (BSP_TIM_PWM_PERIOD_COUNTS - 1UL)

/* 0.5 us dead time */
#define BSP_TIM_PWM_DEADTIME_NS 500UL

/* Internal CH3 PWM1 rising edge near the top of the up-counting half-cycle.
 * At the FOC duty cap 0.92, the low-side gates have 1.75 us before this edge:
 * 0.5 us dead time + 1.25 us settling. The 0.675 us ADC acquisition then fits
 * across the counter peak, before any low-side gate turns off on descent.
 * CH3 drives TRGO only; its pin output stays disabled.
 */
#define BSP_TIM_ADC_TRIGGER_CHANNEL TIMER_CH_3
#define BSP_TIM_ADC_TRIGGER_PERMILLE 990UL

/* 初始占空比：500 / 1000 = 50% */
#define BSP_TIM_INITIAL_DUTY_PERMILLE 500U

/*
 * GD32 TIMER0_CH0 对应 STM32 风格的 Channel 1；
 * GD32 的通道编号从 0 开始。
 */
#define BSP_TIM_CHANNEL_1 TIMER_CH_0
#define BSP_TIM_CHANNEL_2 TIMER_CH_1
#define BSP_TIM_CHANNEL_3 TIMER_CH_2

#define BSP_TIM_CHANNEL_A BSP_TIM_CHANNEL_1
#define BSP_TIM_CHANNEL_B BSP_TIM_CHANNEL_2
#define BSP_TIM_CHANNEL_C BSP_TIM_CHANNEL_3

/*
 * 1ms基础定时器。
 *
 * TIMER5属于APB1基础定时器，不占用GPIO。
 *
 * 当前时钟树：
 *   SystemCoreClock = 120 MHz
 *   APB1            = 60 MHz
 *   TIMER5 clock    = 120 MHz
 *
 * PSC = 119：
 *   120 MHz / (119 + 1) = 1 MHz
 *
 * ARR = 999：
 *   1 MHz / (999 + 1) = 1 kHz = 1 ms
 */
#define BSP_TIM_TICK_INSTANCE TIMER5
#define BSP_TIM_TICK_TIMER_CLOCK_HZ 120000000UL
#define BSP_TIM_TICK_COUNTER_CLOCK_HZ 1000000UL
#define BSP_TIM_TICK_FREQUENCY_HZ 1000UL

#define BSP_TIM_TICK_PRESCALER         \
    ((BSP_TIM_TICK_TIMER_CLOCK_HZ /    \
      BSP_TIM_TICK_COUNTER_CLOCK_HZ) - \
     1UL)

#define BSP_TIM_TICK_PERIOD           \
    ((BSP_TIM_TICK_COUNTER_CLOCK_HZ / \
      BSP_TIM_TICK_FREQUENCY_HZ) -    \
     1UL)

#define BSP_TIM_TICK_IRQn TIMER5_IRQn

/*
 * ADC/FOC中断优先级为0；
 * UART及UART DMA为1；
 * 1ms任务定时器使用2。
 */
#define BSP_TIM_TICK_IRQ_PREEMPT_PRIORITY 2U
#define BSP_TIM_TICK_IRQ_SUB_PRIORITY 0U

    typedef enum
    {
        BSP_TIM_OK = 0U,
        BSP_TIM_ERROR
    } BSP_TIM_StatusTypeDef;

    typedef enum
    {
        BSP_TIM_STATE_RESET = 0U,
        BSP_TIM_STATE_READY,
        BSP_TIM_STATE_RUNNING,
        BSP_TIM_STATE_ERROR
    } BSP_TIM_StateTypeDef;

    /* 风格参考 STM32 HAL 的 TIM_Base_InitTypeDef */
    typedef struct
    {
        uint16_t Prescaler;
        uint16_t CounterMode;
        uint32_t Period;
        uint16_t ClockDivision;
        uint8_t RepetitionCounter;
        uint32_t DeadTimeNs;
    } BSP_TIM_Base_InitTypeDef;

    /* 风格参考 STM32 HAL 的 TIM_HandleTypeDef */
    typedef struct
    {
        uint32_t Instance;
        BSP_TIM_Base_InitTypeDef Init;
        volatile BSP_TIM_StateTypeDef State;
    } BSP_TIM_HandleTypeDef;

    extern BSP_TIM_HandleTypeDef htim0;
    extern BSP_TIM_HandleTypeDef htim5;
    /*
     * 初始化 TIMER0 和 PWM GPIO。
     * 初始化结束后主输出开关 POEN 仍为关闭状态。
     */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_Init(
        BSP_TIM_HandleTypeDef *htim);

    /* 同时开启三路主输出和三路互补输出 */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_Start(
        BSP_TIM_HandleTypeDef *htim);

    /* 关闭 TIMER0 主输出，6 个 PWM 引脚进入配置的空闲状态 */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_Stop(
        BSP_TIM_HandleTypeDef *htim);

    /*
     * 设置单路比较值。
     *
     * Compare允许范围：
     *   0             ：主输出恒为无效，互补输出恒为有效
     *   Period + 1    ：主输出恒为有效，互补输出恒为无效
     */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetCompare(
        BSP_TIM_HandleTypeDef *htim,
        uint16_t Channel,
        uint32_t Compare);

    /*
     * 同时更新A/B/C三相比较值。
     * 运行期间借助CCR预装载，在更新事件统一生效。
     */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetCompare3(
        BSP_TIM_HandleTypeDef *htim,
        uint32_t CompareA,
        uint32_t CompareB,
        uint32_t CompareC);

    /* 设置单路占空比，DutyPermille范围0~1000 */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetDuty(
        BSP_TIM_HandleTypeDef *htim,
        uint16_t Channel,
        uint16_t DutyPermille);

    /* 同时设置三相占空比，参数范围0~1000 */
    BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetDuty3(
        BSP_TIM_HandleTypeDef *htim,
        uint16_t DutyA,
        uint16_t DutyB,
        uint16_t DutyC);

    /*
     * 初始化TIMER5为1ms基础定时器。
     *
     * 初始化完成后定时器不会自动启动。
     */
    BSP_TIM_StatusTypeDef BSP_TIM_Base_Init(
        BSP_TIM_HandleTypeDef *htim);

    /* 启动TIMER5及其1ms更新中断 */
    BSP_TIM_StatusTypeDef BSP_TIM_Base_Start_IT(
        BSP_TIM_HandleTypeDef *htim);

    /* 停止TIMER5及其更新中断 */
    BSP_TIM_StatusTypeDef BSP_TIM_Base_Stop_IT(
        BSP_TIM_HandleTypeDef *htim);

    /* TIMER5中断内部处理函数 */
    void BSP_TIM_Base_IRQHandler(
        BSP_TIM_HandleTypeDef *htim);

    /*
     * 获取从TIMER5启动后累计的毫秒数。
     * 大约49.7天后自然回绕。
     */
    uint32_t BSP_TIM_GetTick(void);

    /*
     * 1ms周期回调。
     *
     * 该函数在TIMER5中断中执行。
     * 用户可以在其他.c文件中重新实现。
     */
    void BSP_TIM_PeriodElapsedCallback(
        BSP_TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* BSP_TIM_H */
