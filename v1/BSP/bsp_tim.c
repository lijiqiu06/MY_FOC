#include "bsp_tim.h"
#include "gd32f30x_misc.h"
#include "gd32f30x_rcu.h"
#include "gd32f30x_gpio.h"

#define BSP_TIM_DEADTIME_MAX_TICKS 1008UL
#define BSP_TIM_NS_PER_SECOND 1000000000ULL

BSP_TIM_HandleTypeDef htim0 =
    {
        TIMER0,
        {
            0U,                        /* Prescaler */
            TIMER_COUNTER_CENTER_BOTH, /* CounterMode */
            BSP_TIM_PWM_ARR,           /* Period/ARR */
            TIMER_CKDIV_DIV1,          /* ClockDivision */
            1U,                        /* RepetitionCounter */
            BSP_TIM_PWM_DEADTIME_NS    /* DeadTimeNs */
        },
        BSP_TIM_STATE_RESET};

/*
 * TIMER5基础定时器句柄。
 *
 * 120 MHz / (119 + 1) / (999 + 1)
 * = 1000 Hz
 * = 1 ms
 */
BSP_TIM_HandleTypeDef htim5 =
    {
        BSP_TIM_TICK_INSTANCE,

        {(uint16_t)BSP_TIM_TICK_PRESCALER,
         TIMER_COUNTER_EDGE,
         BSP_TIM_TICK_PERIOD,
         TIMER_CKDIV_DIV1,
         0U,
         0UL},

        BSP_TIM_STATE_RESET};

/*
 * TIMER5累计毫秒数。
 */
volatile uint32_t s_timTickMs = 0UL;

static uint8_t BSP_TIM_IsValidHandle(
    const BSP_TIM_HandleTypeDef *htim);

static uint8_t BSP_TIM_IsValidChannel(
    uint16_t Channel);

static uint8_t BSP_TIM_DeadTimeEncode(
    uint32_t DeadTimeNs);

static uint32_t BSP_TIM_DutyToCompare(
    const BSP_TIM_HandleTypeDef *htim,
    uint16_t DutyPermille);

static void BSP_TIM_PWM_MspInit(
    BSP_TIM_HandleTypeDef *htim);

static void BSP_TIM_PWM_ConfigChannel(
    uint32_t Timer,
    uint16_t Channel,
    uint32_t Pulse);

/*
 * 检查当前是否是本BSP支持的TIMER0句柄。
 */
static uint8_t BSP_TIM_IsValidHandle(
    const BSP_TIM_HandleTypeDef *htim)
{
    if (htim == 0)
    {
        return 0U;
    }

    if (htim->Instance != TIMER0)
    {
        return 0U;
    }

    return 1U;
}

/*
 * TIMER0只有CH0、CH1、CH2用于三相互补PWM。
 */
static uint8_t BSP_TIM_IsValidChannel(
    uint16_t Channel)
{
    if ((Channel == BSP_TIM_CHANNEL_A) ||
        (Channel == BSP_TIM_CHANNEL_B) ||
        (Channel == BSP_TIM_CHANNEL_C))
    {
        return 1U;
    }

    return 0U;
}

/*
 * 将死区时间ns转换为TIMER_CCHP.DTCFG编码。
 *
 * CKDIV = DIV1时：
 *
 *   0xx: DeadTime = DTG[7:0]            * tDTS
 *   10x: DeadTime = (64 + DTG[5:0]) * 2 * tDTS
 *   110: DeadTime = (32 + DTG[4:0]) * 8 * tDTS
 *   111: DeadTime = (32 + DTG[4:0]) *16 * tDTS
 *
 * 120 MHz时tDTS约为8.333 ns。
 * 1000 ns对应120个tDTS，因此编码为120，即0x78。
 */
static uint8_t BSP_TIM_DeadTimeEncode(
    uint32_t DeadTimeNs)
{
    uint64_t product;
    uint32_t ticks;
    uint32_t value;

    product = (uint64_t)DeadTimeNs *
              (uint64_t)BSP_TIM_TIMER_CLOCK_HZ;

    ticks = (uint32_t)((product + BSP_TIM_NS_PER_SECOND - 1ULL) /
                       BSP_TIM_NS_PER_SECOND);

    if (ticks <= 127UL)
    {
        return (uint8_t)ticks;
    }

    if (ticks <= 254UL)
    {
        value = (ticks + 1UL) / 2UL;

        if (value < 64UL)
        {
            value = 64UL;
        }

        return (uint8_t)(0x80UL | (value - 64UL));
    }

    if (ticks <= 504UL)
    {
        value = (ticks + 7UL) / 8UL;

        if (value < 32UL)
        {
            value = 32UL;
        }

        return (uint8_t)(0xC0UL | (value - 32UL));
    }

    if (ticks <= BSP_TIM_DEADTIME_MAX_TICKS)
    {
        value = (ticks + 15UL) / 16UL;

        if (value < 32UL)
        {
            value = 32UL;
        }

        return (uint8_t)(0xE0UL | (value - 32UL));
    }

    /* 超出硬件范围时饱和到最大死区 */
    return 0xFFU;
}

/*
 * 千分比占空比转换为CCR。
 *
 * 使用Period + 1是因为计数范围为0~ARR。
 */
static uint32_t BSP_TIM_DutyToCompare(
    const BSP_TIM_HandleTypeDef *htim,
    uint16_t DutyPermille)
{
    uint32_t periodCounts;

    periodCounts = htim->Init.Period + 1UL;

    return (periodCounts * (uint32_t)DutyPermille + 500UL) /
           1000UL;
}

/*
 * TIMER0底层时钟和GPIO初始化。
 *
 * TIMER0默认映射：
 *   PA8  -> TIMER0_CH0
 *   PA9  -> TIMER0_CH1
 *   PA10 -> TIMER0_CH2
 *
 *   PB13 -> TIMER0_CH0_ON
 *   PB14 -> TIMER0_CH1_ON
 *   PB15 -> TIMER0_CH2_ON
 */
static void BSP_TIM_PWM_MspInit(
    BSP_TIM_HandleTypeDef *htim)
{
    if ((htim == 0) || (htim->Instance != TIMER0))
    {
        return;
    }

    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_TIMER0);

    /*
     * 强制TIMER0使用默认映射。
     * 清除AFIO_PCF0中的TIMER0_REMAP位。
     */
    gpio_pin_remap_config(GPIO_TIMER0_FULL_REMAP, DISABLE);

    /*
     * TIMER配置完成且POEN保持关闭后，再切换GPIO到复用输出，
     * 减少初始化过程中产生异常脉冲的可能。
     */
    gpio_init(GPIOA,
              GPIO_MODE_AF_PP,
              GPIO_OSPEED_50MHZ,
              GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10);

    gpio_init(GPIOB,
              GPIO_MODE_AF_PP,
              GPIO_OSPEED_50MHZ,
              GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);
}

/*
 * 配置一路PWM以及对应的互补输出。
 */
static void BSP_TIM_PWM_ConfigChannel(
    uint32_t Timer,
    uint16_t Channel,
    uint32_t Pulse)
{
    timer_channel_output_mode_config(
        Timer,
        Channel,
        TIMER_OC_MODE_PWM0);

    timer_channel_output_pulse_value_config(
        Timer,
        Channel,
        Pulse);

    /*
     * 使能CCR预装载。
     * FOC更新CCR时，新值在更新事件到来时才真正生效。
     */
    timer_channel_output_shadow_config(
        Timer,
        Channel,
        TIMER_OC_SHADOW_ENABLE);
}

/*
 * 初始化20 kHz中心对齐三相互补PWM。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_Init(
    BSP_TIM_HandleTypeDef *htim)
{
    timer_parameter_struct timerInit;
    timer_oc_parameter_struct ocInit;
    timer_break_parameter_struct breakInit;
    uint32_t initialCompare;
    uint64_t deadTimeProduct;

    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if (SystemCoreClock != BSP_TIM_TIMER_CLOCK_HZ)
    {
        htim->State = BSP_TIM_STATE_ERROR;
        return BSP_TIM_ERROR;
    }

    if (htim->Init.Period > 0xFFFFUL)
    {
        htim->State = BSP_TIM_STATE_ERROR;
        return BSP_TIM_ERROR;
    }

    deadTimeProduct =
        (uint64_t)htim->Init.DeadTimeNs *
        (uint64_t)BSP_TIM_TIMER_CLOCK_HZ;

    if (deadTimeProduct >
        ((uint64_t)BSP_TIM_DEADTIME_MAX_TICKS *
         BSP_TIM_NS_PER_SECOND))
    {
        htim->State = BSP_TIM_STATE_ERROR;
        return BSP_TIM_ERROR;
    }

    /*
     * 先开启外设时钟，但暂不将GPIO切到复用功能。
     */
    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_TIMER0);

    gpio_pin_remap_config(GPIO_TIMER0_FULL_REMAP, DISABLE);

    timer_deinit(htim->Instance);
    timer_disable(htim->Instance);
    timer_primary_output_config(htim->Instance, DISABLE);

    /*
     * 基本计数器配置。
     */
    timer_struct_para_init(&timerInit);

    timerInit.prescaler = htim->Init.Prescaler;
    timerInit.alignedmode = htim->Init.CounterMode;
    timerInit.counterdirection = TIMER_COUNTER_UP;
    timerInit.period = htim->Init.Period;
    timerInit.clockdivision = htim->Init.ClockDivision;
    timerInit.repetitioncounter = htim->Init.RepetitionCounter;

    timer_init(htim->Instance, &timerInit);
    timer_auto_reload_shadow_enable(htim->Instance);

    /*
     * 三相主输出和互补输出：
     *   CHx  有效电平为高
     *   CHxN 有效电平为高
     *
     * CHxN在定时器内部自动由CHx生成互补关系，
     * 不需要为低桥单独计算另外三个CCR。
     */
    timer_channel_output_struct_para_init(&ocInit);

    ocInit.outputstate = TIMER_CCX_ENABLE;
    ocInit.outputnstate = TIMER_CCXN_ENABLE;
    ocInit.ocpolarity = TIMER_OC_POLARITY_HIGH;
    ocInit.ocnpolarity = TIMER_OCN_POLARITY_HIGH;
    ocInit.ocidlestate = TIMER_OC_IDLE_STATE_LOW;
    ocInit.ocnidlestate = TIMER_OCN_IDLE_STATE_LOW;

    timer_channel_output_config(
        htim->Instance,
        BSP_TIM_CHANNEL_A,
        &ocInit);

    timer_channel_output_config(
        htim->Instance,
        BSP_TIM_CHANNEL_B,
        &ocInit);

    timer_channel_output_config(
        htim->Instance,
        BSP_TIM_CHANNEL_C,
        &ocInit);

    initialCompare = BSP_TIM_DutyToCompare(
        htim,
        BSP_TIM_INITIAL_DUTY_PERMILLE);

    BSP_TIM_PWM_ConfigChannel(
        htim->Instance,
        BSP_TIM_CHANNEL_A,
        initialCompare);

    BSP_TIM_PWM_ConfigChannel(
        htim->Instance,
        BSP_TIM_CHANNEL_B,
        initialCompare);

    BSP_TIM_PWM_ConfigChannel(
        htim->Instance,
        BSP_TIM_CHANNEL_C,
        initialCompare);

    /* The update event occurs at CNT=0 on this RCR=1 configuration, where
     * PWM0 high-side outputs are active and low-side shunts cannot measure
     * phase current. Use the unused CH3 reference instead. PWM1 rises once
     * on ascent near ARR, then falls on descent: one ADC trigger per period.
     * O3CPRE is internal and remains available with POEN off for zero-current
     * calibration; neither the CH3 pin nor a complementary output is enabled.
     */
    timer_channel_output_struct_para_init(&ocInit);
    ocInit.outputstate = TIMER_CCX_DISABLE;
    ocInit.outputnstate = TIMER_CCXN_DISABLE;
    timer_channel_output_config(
        htim->Instance,
        BSP_TIM_ADC_TRIGGER_CHANNEL,
        &ocInit);
    timer_channel_output_mode_config(
        htim->Instance,
        BSP_TIM_ADC_TRIGGER_CHANNEL,
        TIMER_OC_MODE_PWM1);
    timer_channel_output_pulse_value_config(
        htim->Instance,
        BSP_TIM_ADC_TRIGGER_CHANNEL,
        ((htim->Init.Period + 1UL) * BSP_TIM_ADC_TRIGGER_PERMILLE) / 1000UL);
    timer_channel_output_shadow_config(
        htim->Instance,
        BSP_TIM_ADC_TRIGGER_CHANNEL,
        TIMER_OC_SHADOW_ENABLE);
    timer_master_output_trigger_source_select(
        htim->Instance,
        TIMER_TRI_OUT_SRC_O3CPRE);

    /*
     * 死区及安全输出配置。
     *
     * 当前没有看到PB12/TIMER0_BRKIN对应的硬件故障输入，
     * 因此暂时关闭Break。以后若驱动器FAULT接到PB12，
     * 应当启用TIMER_BREAK_ENABLE。
     */
    timer_break_struct_para_init(&breakInit);

    breakInit.runoffstate = TIMER_ROS_STATE_ENABLE;
    breakInit.ideloffstate = TIMER_IOS_STATE_ENABLE;
    breakInit.deadtime =
        BSP_TIM_DeadTimeEncode(htim->Init.DeadTimeNs);
    breakInit.breakpolarity = TIMER_BREAK_POLARITY_LOW;
    breakInit.outputautostate = TIMER_OUTAUTO_DISABLE;
    breakInit.protectmode = TIMER_CCHP_PROT_OFF;
    breakInit.breakstate = TIMER_BREAK_DISABLE;

    timer_break_config(htim->Instance, &breakInit);

    /*
     * 主输出保持关闭。
     * 即使通道CHxEN/CHxNEN已经打开，没有POEN也不会输出PWM。
     */
    timer_primary_output_config(htim->Instance, DISABLE);

    /*
     * 产生一次更新事件，把ARR和三个CCR预装载值同步装入。
     */
    timer_event_software_generate(
        htim->Instance,
        TIMER_EVENT_SRC_UPG);

    timer_flag_clear(
        htim->Instance,
        TIMER_FLAG_UP);

    /*
     * 最后切换GPIO复用功能。
     */
    BSP_TIM_PWM_MspInit(htim);

    htim->State = BSP_TIM_STATE_READY;

    return BSP_TIM_OK;
}

/*
 * 开启计数器和高级定时器主输出。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_Start(
    BSP_TIM_HandleTypeDef *htim)
{
    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if (htim->State != BSP_TIM_STATE_READY)
    {
        return BSP_TIM_ERROR;
    }

    /*
     * 先启动计数器，再打开POEN总输出开关。
     */
    timer_enable(htim->Instance);
    timer_primary_output_config(htim->Instance, ENABLE);

    htim->State = BSP_TIM_STATE_RUNNING;

    return BSP_TIM_OK;
}

/*
 * 关闭六路PWM输出。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_Stop(
    BSP_TIM_HandleTypeDef *htim)
{
    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if ((htim->State != BSP_TIM_STATE_RUNNING) &&
        (htim->State != BSP_TIM_STATE_READY))
    {
        return BSP_TIM_ERROR;
    }

    /*
     * 先关闭POEN，确保主输出和互补输出都被关断，
     * 然后停止计数器。
     */
    timer_primary_output_config(htim->Instance, DISABLE);
    timer_disable(htim->Instance);
    timer_counter_value_config(htim->Instance, 0U);

    htim->State = BSP_TIM_STATE_READY;

    return BSP_TIM_OK;
}

/*
 * 修改单路CCR。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetCompare(
    BSP_TIM_HandleTypeDef *htim,
    uint16_t Channel,
    uint32_t Compare)
{
    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if (BSP_TIM_IsValidChannel(Channel) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if ((htim->State != BSP_TIM_STATE_READY) &&
        (htim->State != BSP_TIM_STATE_RUNNING))
    {
        return BSP_TIM_ERROR;
    }

    if (Compare > (htim->Init.Period + 1UL))
    {
        return BSP_TIM_ERROR;
    }

    timer_channel_output_pulse_value_config(
        htim->Instance,
        Channel,
        Compare);

    /*
     * 定时器未运行时没有自然更新事件，
     * 主动产生一次更新，让新CCR立即进入工作寄存器。
     */
    if (htim->State == BSP_TIM_STATE_READY)
    {
        timer_event_software_generate(
            htim->Instance,
            TIMER_EVENT_SRC_UPG);

        timer_flag_clear(
            htim->Instance,
            TIMER_FLAG_UP);
    }

    return BSP_TIM_OK;
}

/*
 * 同时更新三相CCR。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetCompare3(
    BSP_TIM_HandleTypeDef *htim,
    uint32_t CompareA,
    uint32_t CompareB,
    uint32_t CompareC)
{
    uint32_t compareMax;

    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if ((htim->State != BSP_TIM_STATE_READY) &&
        (htim->State != BSP_TIM_STATE_RUNNING))
    {
        return BSP_TIM_ERROR;
    }

    compareMax = htim->Init.Period + 1UL;

    if ((CompareA > compareMax) ||
        (CompareB > compareMax) ||
        (CompareC > compareMax))
    {
        return BSP_TIM_ERROR;
    }

    /*
     * 暂时禁止更新事件，避免写三个CCR的过程中恰好发生更新，
     * 从而导致某一个PWM周期混用新旧占空比。
     */
    timer_update_event_disable(htim->Instance);

    timer_channel_output_pulse_value_config(
        htim->Instance,
        BSP_TIM_CHANNEL_A,
        CompareA);

    timer_channel_output_pulse_value_config(
        htim->Instance,
        BSP_TIM_CHANNEL_B,
        CompareB);

    timer_channel_output_pulse_value_config(
        htim->Instance,
        BSP_TIM_CHANNEL_C,
        CompareC);

    timer_update_event_enable(htim->Instance);

    if (htim->State == BSP_TIM_STATE_READY)
    {
        timer_event_software_generate(
            htim->Instance,
            TIMER_EVENT_SRC_UPG);

        timer_flag_clear(
            htim->Instance,
            TIMER_FLAG_UP);
    }

    return BSP_TIM_OK;
}

/*
 * 设置单路千分比占空比。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetDuty(
    BSP_TIM_HandleTypeDef *htim,
    uint16_t Channel,
    uint16_t DutyPermille)
{
    uint32_t compare;

    if (DutyPermille > 1000U)
    {
        return BSP_TIM_ERROR;
    }

    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    compare = BSP_TIM_DutyToCompare(
        htim,
        DutyPermille);

    return BSP_TIM_PWM_SetCompare(
        htim,
        Channel,
        compare);
}

/*
 * 同时设置三相千分比占空比。
 */
BSP_TIM_StatusTypeDef BSP_TIM_PWM_SetDuty3(
    BSP_TIM_HandleTypeDef *htim,
    uint16_t DutyA,
    uint16_t DutyB,
    uint16_t DutyC)
{
    uint32_t compareA;
    uint32_t compareB;
    uint32_t compareC;

    if ((DutyA > 1000U) ||
        (DutyB > 1000U) ||
        (DutyC > 1000U))
    {
        return BSP_TIM_ERROR;
    }

    if (BSP_TIM_IsValidHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    compareA = BSP_TIM_DutyToCompare(htim, DutyA);
    compareB = BSP_TIM_DutyToCompare(htim, DutyB);
    compareC = BSP_TIM_DutyToCompare(htim, DutyC);

    return BSP_TIM_PWM_SetCompare3(
        htim,
        compareA,
        compareB,
        compareC);
}

/*
 * 检查是否是本BSP使用的TIMER5基础定时器。
 *
 * 该函数与原有TIMER0 PWM句柄检查相互独立。
 */
static uint8_t BSP_TIM_IsValidBaseHandle(
    const BSP_TIM_HandleTypeDef *htim)
{
    if (htim == 0)
    {
        return 0U;
    }

    if (htim->Instance != BSP_TIM_TICK_INSTANCE)
    {
        return 0U;
    }

    return 1U;
}

/*
 * 初始化TIMER5为1ms基础定时器。
 */
BSP_TIM_StatusTypeDef BSP_TIM_Base_Init(
    BSP_TIM_HandleTypeDef *htim)
{
    timer_parameter_struct timerInit;

    if (BSP_TIM_IsValidBaseHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    /*
     * 当前参数按照120 MHz定时器时钟计算。
     */
    if (SystemCoreClock !=
        BSP_TIM_TICK_TIMER_CLOCK_HZ)
    {
        htim->State = BSP_TIM_STATE_ERROR;
        return BSP_TIM_ERROR;
    }

    if ((htim->Init.Prescaler > 0xFFFFU) ||
        (htim->Init.Period > 0xFFFFUL))
    {
        htim->State = BSP_TIM_STATE_ERROR;
        return BSP_TIM_ERROR;
    }

    rcu_periph_clock_enable(RCU_TIMER5);

    timer_disable(htim->Instance);
    timer_deinit(htim->Instance);

    timer_struct_para_init(&timerInit);

    timerInit.prescaler =
        htim->Init.Prescaler;

    timerInit.alignedmode =
        TIMER_COUNTER_EDGE;

    timerInit.counterdirection =
        TIMER_COUNTER_UP;

    timerInit.period =
        htim->Init.Period;

    timerInit.clockdivision =
        TIMER_CKDIV_DIV1;

    timerInit.repetitioncounter =
        0U;

    /*
     * timer_init()会自动产生一次更新事件，
     * 将PSC和ARR装入实际工作寄存器。
     */
    timer_init(
        htim->Instance,
        &timerInit);

    timer_auto_reload_shadow_enable(
        htim->Instance);

    timer_interrupt_disable(
        htim->Instance,
        TIMER_INT_UP);

    timer_interrupt_flag_clear(
        htim->Instance,
        TIMER_INT_FLAG_UP);

    timer_counter_value_config(
        htim->Instance,
        0U);

    nvic_irq_enable(
        BSP_TIM_TICK_IRQn,
        BSP_TIM_TICK_IRQ_PREEMPT_PRIORITY,
        BSP_TIM_TICK_IRQ_SUB_PRIORITY);

    s_timTickMs = 0UL;
    htim->State = BSP_TIM_STATE_READY;

    return BSP_TIM_OK;
}

/*
 * 启动TIMER5和1ms更新中断。
 */
BSP_TIM_StatusTypeDef BSP_TIM_Base_Start_IT(
    BSP_TIM_HandleTypeDef *htim)
{
    if (BSP_TIM_IsValidBaseHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if (htim->State != BSP_TIM_STATE_READY)
    {
        return BSP_TIM_ERROR;
    }

    timer_disable(htim->Instance);

    timer_counter_value_config(
        htim->Instance,
        0U);

    timer_interrupt_flag_clear(
        htim->Instance,
        TIMER_INT_FLAG_UP);

    htim->State = BSP_TIM_STATE_RUNNING;

    timer_interrupt_enable(
        htim->Instance,
        TIMER_INT_UP);

    timer_enable(htim->Instance);

    return BSP_TIM_OK;
}

/*
 * 停止TIMER5和更新中断。
 */
BSP_TIM_StatusTypeDef BSP_TIM_Base_Stop_IT(
    BSP_TIM_HandleTypeDef *htim)
{
    if (BSP_TIM_IsValidBaseHandle(htim) == 0U)
    {
        return BSP_TIM_ERROR;
    }

    if ((htim->State != BSP_TIM_STATE_RUNNING) &&
        (htim->State != BSP_TIM_STATE_READY))
    {
        return BSP_TIM_ERROR;
    }

    timer_disable(htim->Instance);

    timer_interrupt_disable(
        htim->Instance,
        TIMER_INT_UP);

    timer_interrupt_flag_clear(
        htim->Instance,
        TIMER_INT_FLAG_UP);

    timer_counter_value_config(
        htim->Instance,
        0U);

    htim->State = BSP_TIM_STATE_READY;

    return BSP_TIM_OK;
}

/*
 * TIMER5中断内部处理。
 */
void BSP_TIM_Base_IRQHandler(
    BSP_TIM_HandleTypeDef *htim)
{
    if (BSP_TIM_IsValidBaseHandle(htim) == 0U)
    {
        return;
    }

    if (timer_interrupt_flag_get(
            htim->Instance,
            TIMER_INT_FLAG_UP) == SET)
    {
        /*
         * 先清除中断标志，再执行用户回调。
         */
        timer_interrupt_flag_clear(
            htim->Instance,
            TIMER_INT_FLAG_UP);

        if (htim->State == BSP_TIM_STATE_RUNNING)
        {
            s_timTickMs++;

            BSP_TIM_PeriodElapsedCallback(htim);
        }
    }
}

/*
 * 获取累计毫秒数。
 *
 * Cortex-M4对齐的32位读写是原子的。
 */
uint32_t BSP_TIM_GetTick(void)
{
    return s_timTickMs;
}

/*
 * TIMER5实际中断入口。
 *
 * 已放在bsp_tim.c中，不要再在gd32f30x_it.c
 * 中重复定义TIMER5_IRQHandler。
 */
void TIMER5_IRQHandler(void)
{
    BSP_TIM_Base_IRQHandler(&htim5);
}

/*
 * 1ms弱回调。
 *
 * 使用__attribute__((weak))，兼容当前ARMCC5工程。
 */
__attribute__((weak)) void BSP_TIM_PeriodElapsedCallback(
    BSP_TIM_HandleTypeDef *htim)
{
    (void)htim;
}
