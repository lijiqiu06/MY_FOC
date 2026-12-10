#include "motor_selftest.h"

#include "bsp_tim.h"
#include "systick.h"

#include "gd32f30x_gpio.h"

/*
 * 当前工程的物理相位映射：
 *
 * A相：
 *   PA10 -> TIMER0_CH2
 *   PB15 -> TIMER0_CH2_ON
 *
 * B相：
 *   PA9  -> TIMER0_CH1
 *   PB14 -> TIMER0_CH1_ON
 *
 * C相：
 *   PA8  -> TIMER0_CH0
 *   PB13 -> TIMER0_CH0_ON
 */
#define MOTOR_PHASE_A_LOW_GPIO        GPIOB
#define MOTOR_PHASE_A_LOW_PIN         GPIO_PIN_15

#define MOTOR_PHASE_B_LOW_GPIO        GPIOB
#define MOTOR_PHASE_B_LOW_PIN         GPIO_PIN_14

#define MOTOR_PHASE_C_LOW_GPIO        GPIOB
#define MOTOR_PHASE_C_LOW_PIN         GPIO_PIN_13

#define MOTOR_ALL_LOW_PINS            \
    (MOTOR_PHASE_A_LOW_PIN |          \
     MOTOR_PHASE_B_LOW_PIN |          \
     MOTOR_PHASE_C_LOW_PIN)

typedef enum
{
    MOTOR_PHASE_A = 0U,
    MOTOR_PHASE_B,
    MOTOR_PHASE_C
} Motor_PhaseTypeDef;

static void Motor_SelfTest_AllLowOff(void);
static void Motor_SelfTest_LowGPIOInit(void);

static void Motor_SelfTest_LowOn(
    Motor_PhaseTypeDef phase);

static BSP_TIM_StatusTypeDef Motor_SelfTest_SetHighDuty(
    uint16_t dutyA,
    uint16_t dutyB,
    uint16_t dutyC);

static BSP_TIM_StatusTypeDef Motor_SelfTest_ApplyPattern(
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase,
    uint16_t toneDuty);

static Motor_SelfTestStatusTypeDef Motor_SelfTest_PlayTone(
    Motor_PhaseTypeDef lowPhase,
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase);

static Motor_SelfTestStatusTypeDef Motor_SelfTest_PlayGroup(
    Motor_PhaseTypeDef lowPhase,
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase,
    uint8_t beepCount);

static void Motor_SelfTest_Stop(void);

/*
 * 关闭三个GPIO控制的低桥。
 */
static void Motor_SelfTest_AllLowOff(void)
{
    gpio_bit_reset(
        GPIOB,
        MOTOR_ALL_LOW_PINS);
}

/*
 * 临时将三路低桥引脚改成普通GPIO输出。
 *
 * 先将输出锁存器置低，再改变GPIO模式，
 * 避免模式切换时低桥误导通。
 */
static void Motor_SelfTest_LowGPIOInit(void)
{
    Motor_SelfTest_AllLowOff();

    gpio_init(
        GPIOB,
        GPIO_MODE_OUT_PP,
        GPIO_OSPEED_50MHZ,
        MOTOR_ALL_LOW_PINS);

    Motor_SelfTest_AllLowOff();
}

/*
 * 打开指定相的低桥。
 *
 * 调用前必须保证该相高桥占空比为0。
 */
static void Motor_SelfTest_LowOn(
    Motor_PhaseTypeDef phase)
{
    Motor_SelfTest_AllLowOff();

    switch (phase)
    {
    case MOTOR_PHASE_A:
        gpio_bit_set(
            MOTOR_PHASE_A_LOW_GPIO,
            MOTOR_PHASE_A_LOW_PIN);
        break;

    case MOTOR_PHASE_B:
        gpio_bit_set(
            MOTOR_PHASE_B_LOW_GPIO,
            MOTOR_PHASE_B_LOW_PIN);
        break;

    case MOTOR_PHASE_C:
        gpio_bit_set(
            MOTOR_PHASE_C_LOW_GPIO,
            MOTOR_PHASE_C_LOW_PIN);
        break;

    default:
        break;
    }
}

/*
 * 设置物理A、B、C三相高桥占空比。
 *
 * BSP_TIM_PWM_SetDuty3()的参数对应：
 *
 *   DutyA -> TIMER0_CH0 -> 物理C相
 *   DutyB -> TIMER0_CH1 -> 物理B相
 *   DutyC -> TIMER0_CH2 -> 物理A相
 *
 * 因此这里需要交换物理A相和C相。
 */
static BSP_TIM_StatusTypeDef Motor_SelfTest_SetHighDuty(
    uint16_t dutyA,
    uint16_t dutyB,
    uint16_t dutyC)
{
    return BSP_TIM_PWM_SetDuty3(
        &htim0,
        dutyC,
        dutyB,
        dutyA);
}

/*
 * 设置固定偏置高桥和声音调制高桥。
 *
 * 其余高桥保持0%占空比。
 */
static BSP_TIM_StatusTypeDef Motor_SelfTest_ApplyPattern(
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase,
    uint16_t toneDuty)
{
    uint16_t duty[3];

    duty[MOTOR_PHASE_A] = 0U;
    duty[MOTOR_PHASE_B] = 0U;
    duty[MOTOR_PHASE_C] = 0U;

    duty[fixedHighPhase] =
        MOTOR_SELFTEST_BIAS_DUTY;

    duty[toneHighPhase] =
        toneDuty;

    return Motor_SelfTest_SetHighDuty(
        duty[MOTOR_PHASE_A],
        duty[MOTOR_PHASE_B],
        duty[MOTOR_PHASE_C]);
}

/*
 * 播放一声约500Hz、持续约240ms的声音。
 */
static Motor_SelfTestStatusTypeDef Motor_SelfTest_PlayTone(
    Motor_PhaseTypeDef lowPhase,
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase)
{
    uint32_t cycle;

    /*
     * 切换低桥之前，关闭所有高桥。
     */
    if (Motor_SelfTest_SetHighDuty(
            0U,
            0U,
            0U) != BSP_TIM_OK)
    {
        Motor_SelfTest_AllLowOff();
        return MOTOR_SELFTEST_ERROR;
    }

    /*
     * 等待CCR预装载值生效。
     */
    delay_1ms(1U);

    /*
     * 打开本次测试使用的低桥。
     */
    Motor_SelfTest_LowOn(lowPhase);

    for (cycle = 0UL;
         cycle < MOTOR_SELFTEST_TONE_CYCLES;
         cycle++)
    {
        /*
         * 声音方波低电平。
         */
        if (Motor_SelfTest_ApplyPattern(
                fixedHighPhase,
                toneHighPhase,
                MOTOR_SELFTEST_TONE_DUTY_LOW) !=
            BSP_TIM_OK)
        {
            (void)Motor_SelfTest_SetHighDuty(
                0U,
                0U,
                0U);

            Motor_SelfTest_AllLowOff();

            return MOTOR_SELFTEST_ERROR;
        }

        delay_1ms(
            MOTOR_SELFTEST_HALF_PERIOD_MS);

        /*
         * 声音方波高电平。
         */
        if (Motor_SelfTest_ApplyPattern(
                fixedHighPhase,
                toneHighPhase,
                MOTOR_SELFTEST_TONE_DUTY_HIGH) !=
            BSP_TIM_OK)
        {
            (void)Motor_SelfTest_SetHighDuty(
                0U,
                0U,
                0U);

            Motor_SelfTest_AllLowOff();

            return MOTOR_SELFTEST_ERROR;
        }

        delay_1ms(
            MOTOR_SELFTEST_HALF_PERIOD_MS);
    }

    /*
     * 一声播放结束。
     *
     * 先关闭高桥，再关闭低桥。
     */
    (void)Motor_SelfTest_SetHighDuty(
        0U,
        0U,
        0U);

    delay_1ms(1U);

    Motor_SelfTest_AllLowOff();

    /*
     * 同一组中两声之间的短间隔。
     */
    delay_1ms(
        MOTOR_SELFTEST_BEEP_GAP_MS);

    return MOTOR_SELFTEST_OK;
}

/*
 * 播放一组声音。
 *
 * 第一组调用时beepCount=1；
 * 第二组调用时beepCount=2；
 * 第三组调用时beepCount=3。
 */
static Motor_SelfTestStatusTypeDef Motor_SelfTest_PlayGroup(
    Motor_PhaseTypeDef lowPhase,
    Motor_PhaseTypeDef fixedHighPhase,
    Motor_PhaseTypeDef toneHighPhase,
    uint8_t beepCount)
{
    Motor_SelfTestStatusTypeDef status;
    uint8_t beepIndex;

    if (beepCount == 0U)
    {
        return MOTOR_SELFTEST_ERROR;
    }

    for (beepIndex = 0U;
         beepIndex < beepCount;
         beepIndex++)
    {
        status = Motor_SelfTest_PlayTone(
            lowPhase,
            fixedHighPhase,
            toneHighPhase);

        if (status != MOTOR_SELFTEST_OK)
        {
            return status;
        }
    }

    /*
     * 当前声音组完成后，增加较长间隔，
     * 方便区分下一组。
     */
    delay_1ms(
        MOTOR_SELFTEST_GROUP_GAP_MS);

    return MOTOR_SELFTEST_OK;
}

/*
 * 安全关闭测试输出。
 */
static void Motor_SelfTest_Stop(void)
{
    /*
     * 先关闭高级定时器主输出，
     * 保证三路高桥立即停止输出。
     */
    (void)BSP_TIM_PWM_Stop(&htim0);

    /*
     * 再关闭GPIO控制的三个低桥。
     */
    Motor_SelfTest_AllLowOff();
}

/*
 * 执行三相半桥鸣响自检。
 */
Motor_SelfTestStatusTypeDef Motor_HalfBridgeSelfTest(void)
{
    Motor_SelfTestStatusTypeDef status;

    /*
     * 初始化TIMER0。
     *
     * 初始化完成后POEN仍然关闭。
     */
    if (BSP_TIM_PWM_Init(&htim0) != BSP_TIM_OK)
    {
        return MOTOR_SELFTEST_ERROR;
    }

    /*
     * 自检期间将PB13、PB14、PB15改为普通GPIO，
     * 使三个低桥可以独立控制。
     */
    Motor_SelfTest_LowGPIOInit();

    /*
     * 所有高桥从0%占空比开始。
     */
    if (Motor_SelfTest_SetHighDuty(
            0U,
            0U,
            0U) != BSP_TIM_OK)
    {
        Motor_SelfTest_AllLowOff();
        return MOTOR_SELFTEST_ERROR;
    }

    /*
     * 开启三路高桥PWM。
     *
     * 三路低桥引脚已经切换为GPIO，因此TIMER0的
     * 互补输出不会传到PB13、PB14、PB15。
     */
    if (BSP_TIM_PWM_Start(&htim0) != BSP_TIM_OK)
    {
        Motor_SelfTest_AllLowOff();
        return MOTOR_SELFTEST_ERROR;
    }

    /*
     * 第一组：响1声。
     *
     * B相低桥导通；
     * C相高桥固定偏置；
     * A相高桥输出声音调制。
     */
    status = Motor_SelfTest_PlayGroup(
        MOTOR_PHASE_B,
        MOTOR_PHASE_C,
        MOTOR_PHASE_A,
        1U);

    if (status != MOTOR_SELFTEST_OK)
    {
        Motor_SelfTest_Stop();
        return status;
    }

    /*
     * 第二组：响2声。
     *
     * C相低桥导通；
     * A相高桥固定偏置；
     * B相高桥输出声音调制。
     */
    status = Motor_SelfTest_PlayGroup(
        MOTOR_PHASE_C,
        MOTOR_PHASE_A,
        MOTOR_PHASE_B,
        2U);

    if (status != MOTOR_SELFTEST_OK)
    {
        Motor_SelfTest_Stop();
        return status;
    }

    /*
     * 第三组：响3声。
     *
     * A相低桥导通；
     * B相高桥固定偏置；
     * C相高桥输出声音调制。
     */
    status = Motor_SelfTest_PlayGroup(
        MOTOR_PHASE_A,
        MOTOR_PHASE_B,
        MOTOR_PHASE_C,
        3U);

    Motor_SelfTest_Stop();

    if (status != MOTOR_SELFTEST_OK)
    {
        return status;
    }

    /*
     * 恢复PB13、PB14、PB15的互补PWM复用功能。
     *
     * 重新初始化后TIMER0处于READY状态，
     * 但主输出POEN保持关闭。
     */
    if (BSP_TIM_PWM_Init(&htim0) != BSP_TIM_OK)
    {
        return MOTOR_SELFTEST_ERROR;
    }

    return MOTOR_SELFTEST_OK;
}
