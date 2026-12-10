#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "gd32f30x_rcu.h"
#include "gd32f30x_gpio.h"
#include "gd32f30x_misc.h"



/*
 * 电流结果采用序号锁保护。
 * 防止主循环读取时，ADC中断恰好只更新了其中一相。
 */
static volatile BSP_ADC_CurrentRawTypeDef s_currentRaw =
    {
        0U,
        0U};

/*
 * 偶数：数据稳定
 * 奇数：中断正在更新数据
 */
static volatile uint32_t s_currentSequence = 0U;

static volatile uint8_t s_vbusBusy = 0U;
static volatile uint16_t s_vbusLatest = 0U;

static void BSP_ADC_MspInit(void);
static void BSP_ADC_CommonConfig(uint32_t Adc);
static void BSP_ADC_StartupDelay(void);



/*
 * ADC上电稳定延时。
 *
 * 不依赖SysTick，因此即使systick_config()还没有调用，
 * ADC初始化也不会卡死。
 */
static void
BSP_ADC_StartupDelay(void)
{
    volatile uint32_t count;

    /*
     * 约100 us以上，实际时间取决于编译器优化。
     * count是volatile，循环不会被完全优化掉。
     */
    count = SystemCoreClock / 10000UL;

    while (count > 0UL)
    {
        count--;
        __NOP();
    }
}

/*
 * ADC底层GPIO和时钟初始化。
 */
static void BSP_ADC_MspInit(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);

    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_ADC1);


    /*
     * 120 MHz / 6 = 20 MHz。
     */
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV6);

    /*
     * PA0：U相电流
     * PA1：V相电流
     * PA4：母线电压
     */
    gpio_init(GPIOA,
              GPIO_MODE_AIN,
              GPIO_OSPEED_50MHZ,
              GPIO_PIN_0 |
                  GPIO_PIN_1 |
                  GPIO_PIN_4);
}

/*
 * ADC通用配置。
 */
static void BSP_ADC_CommonConfig(uint32_t Adc)
{
    adc_resolution_config(
        Adc,
        ADC_RESOLUTION_12B);

    adc_data_alignment_config(
        Adc,
        ADC_DATAALIGN_RIGHT);

    adc_special_function_config(
        Adc,
        ADC_SCAN_MODE,
        DISABLE);

    adc_special_function_config(
        Adc,
        ADC_CONTINUOUS_MODE,
        DISABLE);

    adc_special_function_config(
        Adc,
        ADC_INSERTED_CHANNEL_AUTO,
        DISABLE);
}

/*
 * 初始化ADC0和ADC1。
 */
BSP_ADC_StatusTypeDef BSP_ADC_Init(void)
{
    BSP_ADC_MspInit();

    /*
     * 复位ADC寄存器。
     */
    adc_deinit(ADC0);
    adc_deinit(ADC1);

    /*
     * 先保持独立模式，便于分别校准ADC0和ADC1。
     * 校准完成后再切换为双ADC插入同步模式。
     */
    adc_mode_config(ADC_MODE_FREE);

    BSP_ADC_CommonConfig(ADC0);
    BSP_ADC_CommonConfig(ADC1);

    /*
     * ==========================================================
     * ADC0：U相电流，插入组第0通道
     * ==========================================================
     */
    adc_channel_length_config(
        ADC0,
        ADC_INSERTED_CHANNEL,
        1U);

    adc_inserted_channel_config(
        ADC0,
        0U,
        BSP_ADC_CURRENT_U_CHANNEL,
        BSP_ADC_CURRENT_SAMPLE_TIME);

    adc_inserted_channel_offset_config(
        ADC0,
        ADC_INSERTED_CHANNEL_0,
        0U);

    /*
     * ADC0是双ADC模式的主ADC。
     * TIMER0_TRGO只需要配置到ADC0。
     */
    adc_external_trigger_config(
        ADC0,
        ADC_INSERTED_CHANNEL,
        DISABLE);

    adc_external_trigger_source_config(
        ADC0,
        ADC_INSERTED_CHANNEL,
        ADC0_1_EXTTRIG_INSERTED_T0_TRGO);

    /*
     * ==========================================================
     * ADC1：V相电流，插入组第0通道
     * ==========================================================
     */
    adc_channel_length_config(
        ADC1,
        ADC_INSERTED_CHANNEL,
        1U);

    adc_inserted_channel_config(
        ADC1,
        0U,
        BSP_ADC_CURRENT_V_CHANNEL,
        BSP_ADC_CURRENT_SAMPLE_TIME);

    adc_inserted_channel_offset_config(
        ADC1,
        ADC_INSERTED_CHANNEL_0,
        0U);

    // /*
    //  * ADC1是从ADC，由ADC0内部同步启动。
    //  * 不单独打开ADC1外部触发，否则可能造成重复触发。
    //  */
    // adc_external_trigger_config(
    //     ADC1,
    //     ADC_INSERTED_CHANNEL,
    //     DISABLE);

    /*
     * ADC1是双ADC插入并行模式的从ADC。
     *
     * 同步模式要求：
     *   ADC1触发源选择软件触发；
     *   但ADC1的插入组外部触发使能位仍然必须打开。
     */
    adc_external_trigger_source_config(
        ADC1,
        ADC_INSERTED_CHANNEL,
        ADC0_1_2_EXTTRIG_INSERTED_NONE);

    adc_external_trigger_config(
        ADC1,
        ADC_INSERTED_CHANNEL,
        ENABLE);

    /*
     * ==========================================================
     * ADC0：母线电压，常规组第0通道。
     * PA4在GD32F303Cx封装上仅连接ADC0/ADC1，不连接ADC2。
     * ==========================================================
     */
    adc_channel_length_config(
        BSP_ADC_VBUS_PERIPH,
        ADC_ROUTINE_CHANNEL,
        1U);

    adc_routine_channel_config(
        BSP_ADC_VBUS_PERIPH,
        0U,
        BSP_ADC_VBUS_CHANNEL,
        BSP_ADC_VBUS_SAMPLE_TIME);

    /*
     * NONE在本库中表示由SWRCST软件触发。
     */
    adc_external_trigger_source_config(
        BSP_ADC_VBUS_PERIPH,
        ADC_ROUTINE_CHANNEL,
        ADC0_1_2_EXTTRIG_ROUTINE_NONE);

    /*
     * 即使使用软件SWRCST触发，也需要使能ETERC。
     */
    adc_external_trigger_config(
        BSP_ADC_VBUS_PERIPH,
        ADC_ROUTINE_CHANNEL,
        ENABLE);

    /*
     * 先开启所有ADC，再等待稳定并分别校准。
     */
    adc_enable(ADC0);
    adc_enable(ADC1);

    BSP_ADC_StartupDelay();

    adc_calibration_enable(ADC0);
    adc_calibration_enable(ADC1);

    /*
     * ADC0和ADC1切换到插入组同步模式。
     *
     * 一次TIMER0_TRGO：
     *   ADC0同步采PA0
     *   ADC1同步采PA1
     */
    adc_mode_config(ADC_DAUL_INSERTED_PARALLEL);

    /*
     * GD32F30x手册要求同步ADC模式下打开ADC0 DMA位，
     * 即使当前没有真正使用DMA搬运。
     */
    adc_dma_mode_enable(ADC0);

    /*
     * 清除初始化或校准期间可能留下的标志。
     */
    adc_flag_clear(
        ADC0,
        ADC_FLAG_EOIC |
            ADC_FLAG_EOC |
            ADC_FLAG_STIC |
            ADC_FLAG_STRC);

    adc_flag_clear(
        ADC1,
        ADC_FLAG_EOIC |
            ADC_FLAG_EOC |
            ADC_FLAG_STIC |
            ADC_FLAG_STRC);

    s_currentRaw.IU = 0U;
    s_currentRaw.IV = 0U;
    s_currentSequence = 0U;

    s_vbusBusy = 0U;
    s_vbusLatest = 0U;

    /*
     * 只使能主ADC的插入组转换完成中断。
     */
    adc_interrupt_enable(
        ADC0,
        ADC_INT_EOIC);

    nvic_irq_enable(
        ADC0_1_IRQn,
        BSP_ADC_IRQ_PREEMPT_PRIORITY,
        BSP_ADC_IRQ_SUB_PRIORITY);

    /*
     * 所有配置完成后，最后打开TIMER0触发。
     */
    adc_external_trigger_config(
        ADC0,
        ADC_INSERTED_CHANNEL,
        ENABLE);

    adc_external_trigger_config(
        ADC1,
        ADC_INSERTED_CHANNEL,
        ENABLE);

    return BSP_ADC_OK;
}

/*
 * 获取最近一次同步采样结果。
 */
uint32_t BSP_ADC_CurrentGetLatest(
    BSP_ADC_CurrentRawTypeDef *Current)
{
    uint32_t sequenceBegin;
    uint32_t sequenceEnd;
    uint16_t currentU;
    uint16_t currentV;

    if (Current == 0)
    {
        return 0U;
    }

    do
    {
        sequenceBegin = s_currentSequence;

        /*
         * 奇数表示ADC中断正在写入。
         */
        if ((sequenceBegin & 1UL) != 0UL)
        {
            continue;
        }

        __DMB();

        currentU = s_currentRaw.IU;
        currentV = s_currentRaw.IV;

        __DMB();

        sequenceEnd = s_currentSequence;

    } while ((sequenceBegin != sequenceEnd) ||
             ((sequenceEnd & 1UL) != 0UL));

    Current->IU = currentU;
    Current->IV = currentV;

    /*
     * 每个完整样本使序号增加2，因此右移1位得到样本编号。
     */
    return sequenceEnd >> 1U;
}

/*
 * ADC0/ADC1插入同步转换完成中断处理。
 */
void BSP_ADC_IRQHandler(void)
{
    uint16_t currentU;
    uint16_t currentV;

    if (adc_interrupt_flag_get(
            ADC0,
            ADC_INT_FLAG_EOIC) == SET)
    {
        /*
         * 双ADC同步模式下：
         * ADC0插入数据0是U相；
         * ADC1插入数据0是V相。
         */
        currentU = adc_inserted_data_read(
            ADC0,
            ADC_INSERTED_CHANNEL_0);

        currentV = adc_inserted_data_read(
            ADC1,
            ADC_INSERTED_CHANNEL_0);

        /*
         * 进入写入状态：偶数变奇数。
         */
        s_currentSequence++;

        __DMB();

        s_currentRaw.IU = currentU;
        s_currentRaw.IV = currentV;

        __DMB();

        /*
         * 数据写完：奇数变为偶数。
         */
        s_currentSequence++;

        adc_interrupt_flag_clear(
            ADC0,
            ADC_INT_FLAG_EOIC);

        /*
         * ADC1没有开启中断，但其EOIC标志仍可能被置位。
         */
        adc_flag_clear(
            ADC1,
            ADC_FLAG_EOIC);

        BSP_ADC_CurrentConvCpltCallback();
    }
}

/*
 * 弱回调。
 *
 * 用户可在motor_control.c等文件中提供同名函数覆盖它。
 * 注意：该函数处于20kHz ADC中断上下文，避免阻塞操作。
 */
__attribute__((weak)) void BSP_ADC_CurrentConvCpltCallback(void)
{

}

/*
 * 启动一次母线电压转换。
 */
BSP_ADC_StatusTypeDef BSP_ADC_VBusStart(void)
{
    if (s_vbusBusy != 0U)
    {
        return BSP_ADC_BUSY;
    }

    adc_flag_clear(
        BSP_ADC_VBUS_PERIPH,
        ADC_FLAG_EOC);

    s_vbusBusy = 1U;

    adc_software_trigger_enable(
        BSP_ADC_VBUS_PERIPH,
        ADC_ROUTINE_CHANNEL);

    return BSP_ADC_OK;
}

/*
 * 非阻塞查询母线电压转换结果。
 */
BSP_ADC_StatusTypeDef BSP_ADC_VBusPoll(
    uint16_t *Raw)
{
    uint16_t value;

    if (Raw == 0)
    {
        return BSP_ADC_ERROR;
    }

    if (s_vbusBusy == 0U)
    {
        return BSP_ADC_NOT_READY;
    }

    if (adc_flag_get(
            BSP_ADC_VBUS_PERIPH,
            ADC_FLAG_EOC) == RESET)
    {
        return BSP_ADC_BUSY;
    }

    value = adc_routine_data_read(BSP_ADC_VBUS_PERIPH);

    adc_flag_clear(
        BSP_ADC_VBUS_PERIPH,
        ADC_FLAG_EOC);

    s_vbusLatest = value;
    s_vbusBusy = 0U;

    *Raw = value;

    return BSP_ADC_OK;
}

/*
 * 返回最近一次母线电压ADC值。
 */
uint16_t BSP_ADC_VBusGetLatest(void)
{
    return s_vbusLatest;
}

/*
 * 母线电压换算。
 */
uint32_t BSP_ADC_VBusRawToMillivolt(
    uint16_t Raw,
    uint32_t VRefMv,
    uint32_t RTopOhm,
    uint32_t RBottomOhm)
{
    uint64_t numerator;
    uint64_t denominator;

    if (RBottomOhm == 0UL)
    {
        return 0UL;
    }

    if (Raw > BSP_ADC_FULL_SCALE)
    {
        Raw = (uint16_t)BSP_ADC_FULL_SCALE;
    }

    /*
     * Vbus =
     * Raw / 4095
     * * Vref
     * * (RTop + RBottom) / RBottom
     */
    numerator =
        (uint64_t)Raw *
        (uint64_t)VRefMv *
        ((uint64_t)RTopOhm + (uint64_t)RBottomOhm);

    denominator =
        (uint64_t)BSP_ADC_FULL_SCALE *
        (uint64_t)RBottomOhm;

    /* 加入0.5进行四舍五入 */
    numerator += denominator / 2ULL;

    return (uint32_t)(numerator / denominator);
}
