#include "systick.h"
#include "bsp_tim.h"
#include "DRV8323_driver.h"
#include "L1_Orchestration/foc_app.h"
#include "bsp_uart.h"
#include "motor_selftest.h"
/*
 * DRV8323 IDRIVE代码4：
 *   IDRIVEP = 120 mA
 *   IDRIVEN = 240 mA
 */
#define APP_DRV8323_IDRIVEP_CODE 4U
#define APP_DRV8323_IDRIVEN_CODE 4U

/*
 * VDS_LVL代码2：
 *   VDS过流检测阈值 = 0.20 V
 *
 * 这里只用于首次低压、限流调试。
 * 最终必须按 MOSFET 高温RDS(on) 和目标过流值重新计算。
 */
#define APP_DRV8323_VDS_LEVEL_CODE 2U

DRV8323_ConfigTypeDef g_drv8323_config;
DRV8323_FaultTypeDef g_drv8323_faults;
DRV8323_StatusTypeDef g_drv8323_status;

uint16_t g_drv8323_registers[7];
uint8_t g_drv8323_fault_pin;
uint8_t g_drv8323_init_step;

volatile Motor_SelfTestStatusTypeDef g_motor_selftest_status =
    MOTOR_SELFTEST_ERROR;
uint8_t Motor_SelfTest_flag = 0;

/*
 * 生成首次上电使用的安全配置。
 */
static void
APP_DRV8323_BuildConfig(
    DRV8323_ConfigTypeDef *config)
{
    /*
     * 寄存器0x02：
     *   6PWM模式
     *   过温警告通过nFAULT报告
     *   保留CPUV和GDF保护
     *   不使用COAST/BRAKE
     */
    config->DriverControl =
        DRV8323_CTRL_PWM_MODE_6X |
        DRV8323_CTRL_OTW_REP;

    /*
     * 寄存器0x03：
     *   高侧栅极源电流120 mA
     *   高侧栅极灌电流240 mA
     *
     * 不要在这里加入LOCK位，DRV8323_ApplyConfig()
     * 会自动处理解锁。
     */
    config->GateDriveHS =
        DRV8323_HS_IDRIVEP(APP_DRV8323_IDRIVEP_CODE) |
        DRV8323_HS_IDRIVEN(APP_DRV8323_IDRIVEN_CODE);

    /*
     * 寄存器0x04：
     *   TDRIVE = 1 us
     *   低侧栅极源电流120 mA
     *   低侧栅极灌电流240 mA
     *   CBC暂时关闭
     */
    config->GateDriveLS =
        DRV8323_LS_TDRIVE_1000_NS |
        DRV8323_LS_IDRIVEP(APP_DRV8323_IDRIVEP_CODE) |
        DRV8323_LS_IDRIVEN(APP_DRV8323_IDRIVEN_CODE);

    /*
     * 寄存器0x05：
     *   OCP锁存关断
     *   附加死区100 ns
     *   过流去毛刺4 us
     *   VDS阈值0.20 V
     */
    config->OCPControl =
        DRV8323_OCP_TRETRY_4_MS |
        DRV8323_OCP_DEAD_TIME_100_NS |
        DRV8323_OCP_MODE_LATCHED |
        DRV8323_OCP_DEGLITCH_4_US |
        DRV8323_OCP_VDS_LEVEL(
            APP_DRV8323_VDS_LEVEL_CODE);

    /*
     * 寄存器0x06：
     *   使用外部分流电阻：CSA_FET = 0
     *   双向电流模式：VREF_DIV = 1
     *   低侧VDS参考SPx：LS_REF = 0
     *   CSA增益20 V/V
     *   SEN过流保护开启：DIS_SEN = 0
     *   SEN阈值0.25 V
     */
    config->CSAControl =
        DRV8323_CSA_VREF_DIV |
        DRV8323_CSA_GAIN_20_V_V |
        DRV8323_CSA_SEN_LVL_0_25_V;

    /*
     * 调试阶段保持寄存器解锁。
     * 后面稳定后再考虑锁定。
     */
    config->LockAfterWrite = 0U;
}

/*
 * 发生任何初始化错误后停在这里。
 * 可通过Keil Watch查看全局变量。
 */
static void APP_DRV8323_FailStop(void)
{
    (void)BSP_TIM_PWM_Stop(&htim0);
    DRV8323_SetCalibrationPin(0U);

    while (1)
    {
    }
}

int main(void)
{
    uint32_t index;

    systick_config();
    delay_1ms(100U);

    g_drv8323_status = DRV8323_ERROR;
    g_drv8323_fault_pin = 0U;
    g_drv8323_init_step = 1U;

    /*
     * 第1步：初始化TIMER0，但保持POEN关闭。
     * 六路PWM不会输出。
     */
    if (BSP_TIM_PWM_Init(&htim0) != BSP_TIM_OK)
    {
        APP_DRV8323_FailStop();
    }

    if (BSP_TIM_PWM_Stop(&htim0) != BSP_TIM_OK)
    {
        APP_DRV8323_FailStop();
    }

    /*
     * 第2步：生成配置，唤醒DRV8323，
     * 写入所有配置寄存器并自动回读验证。
     */
    g_drv8323_init_step = 2U;

    APP_DRV8323_BuildConfig(&g_drv8323_config);

    g_drv8323_status =
        DRV8323_Init(&g_drv8323_config);

    if (g_drv8323_status != DRV8323_OK)
    {
        APP_DRV8323_FailStop();
    }

    /*
     * 第3步：清除上电期间可能产生的锁存故障。
     */
    g_drv8323_init_step = 3U;

    g_drv8323_status = DRV8323_ClearFaults();

    if (g_drv8323_status != DRV8323_OK)
    {
        APP_DRV8323_FailStop();
    }

    delay_1ms(1U);

    /*
     * 第4步：执行DRV8323内部CSA偏置校准。
     *
     * 数据手册要求CAL保持至少100 us。
     * 当前工程没有微秒延时，所以直接保持1 ms。
     * 此时PWM仍然关闭。
     */
    g_drv8323_init_step = 4U;

    DRV8323_SetCalibrationPin(1U);
    delay_1ms(1U);

    DRV8323_SetCalibrationPin(0U);
    delay_1ms(1U);

    /*
     * 第5步：读取两个故障寄存器。
     */
    g_drv8323_init_step = 5U;

    g_drv8323_status =
        DRV8323_ReadFaults(&g_drv8323_faults);

    if (g_drv8323_status != DRV8323_OK)
    {
        APP_DRV8323_FailStop();
    }

    /*
     * 第6步：读取地址0x00～0x06，
     * 供Keil Watch确认最终配置。
     */
    g_drv8323_init_step = 6U;

    for (index = 0U; index < 7U; index++)
    {
        g_drv8323_status =
            DRV8323_ReadRegister(
                (DRV8323_RegisterTypeDef)index,
                &g_drv8323_registers[index]);

        if (g_drv8323_status != DRV8323_OK)
        {
            APP_DRV8323_FailStop();
        }
    }

    /*
     * 第7步：检查nFAULT。
     */
    g_drv8323_init_step = 7U;
    g_drv8323_fault_pin = DRV8323_IsFaultActive();

    if ((g_drv8323_fault_pin != 0U) ||
        ((g_drv8323_faults.Status1 &
          DRV8323_FAULT1_FAULT) != 0U))
    {
        APP_DRV8323_FailStop();
    }
    /*
     * 0xFF表示配置、校准、读取、故障检查全部通过。
     */
    g_drv8323_init_step = 0xFFU;

    if (Motor_SelfTest_flag == 1)
    { /*
       * DRV8323初始化通过后，执行三相半桥鸣响测试。
       *
       * 正常声音：
       *   第一组响1声
       *   第二组响2声
       *   第三组响3声
       */
        g_motor_selftest_status =
            Motor_HalfBridgeSelfTest();

        /*
         * 自检完成后立即读取DRV8323故障。
         */
        g_drv8323_status =
            DRV8323_ReadFaults(&g_drv8323_faults);

        g_drv8323_fault_pin =
            DRV8323_IsFaultActive();

        /*
         * 以下任意一项异常，都停在这里：
         *   1. 半桥自检函数失败
         *   2. SPI读取失败
         *   3. nFAULT被拉低
         *   4. 任意故障寄存器非0
         */
        if ((g_motor_selftest_status != MOTOR_SELFTEST_OK) ||
            (g_drv8323_status != DRV8323_OK) ||
            (g_drv8323_fault_pin != 0U) ||
            (g_drv8323_faults.Status1 != 0U) ||
            (g_drv8323_faults.Status2 != 0U))
        {
            APP_DRV8323_FailStop();
        }

        /*
         * 半桥测试通过后也停在这里，
         * 暂时不要进入FOC校准和闭环运行。
         */
        while (1)
        {
        }
    }
  
    /*
     * DRV8323配置和校准完成后，才能初始化FOC。
     */
    FOC_App_Init();
    FOC_App_Start();

    while (1)
    {
        /*
         * nFAULT发生时：
         * 先关闭PWM，随后读取故障，最后关闭DRV8323。
         *
         * 不能先拉低ENABLE，否则寄存器和故障状态会复位。
         */
        if (DRV8323_IsFaultActive() != 0U)
        {
            (void)BSP_TIM_PWM_Stop(&htim0);

            (void)DRV8323_ReadFaults(
                &g_drv8323_faults);

            DRV8323_Disable();

            while (1)
            {
            }
        }

        FOC_App_Loop();
    }
}