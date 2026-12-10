static uint16_t FOC_Platform_DutyToPermille(float duty)
{
    if (duty < 0.0f)
    {
        duty = 0.0f;
    }
    else if (duty > 1.0f)
    {
        duty = 1.0f;
    }

    return (uint16_t)(duty * 1000.0f + 0.5f);
}
uint8_t FOC_Platform_ReadVbusVoltage(float *vbus_v)
{
    uint16_t raw;
    BSP_ADC_StatusTypeDef status;

    if (vbus_v == 0)
    {
        return 0U;
    }

    status = BSP_ADC_VBusPoll(&raw);
    if (status == BSP_ADC_OK)
    {
        s_vbus_latest = (float)BSP_ADC_VBusRawToMillivolt(
                            raw,
                            FOC_PLATFORM_VREF_MV,
                            FOC_PLATFORM_VBUS_RTOP_OHM,
                            FOC_PLATFORM_VBUS_RBOTTOM_OHM) /
                        1000.0f;
        s_vbus_valid = 1U;
        s_vbus_cycle = DWT->CYCCNT;
        (void)BSP_ADC_VBusStart();
    }
    else if (status == BSP_ADC_NOT_READY)
    {
        (void)BSP_ADC_VBusStart();
    }

    if (status == BSP_ADC_ERROR) s_vbus_valid = 0U;
    if ((uint32_t)(DWT->CYCCNT - s_vbus_cycle) >
        (SystemCoreClock / 1000000UL) * FOC_SAFETY_VBUS_MAX_AGE_US)
        s_vbus_valid = 0U;
    if (s_vbus_valid == 0U)
    {
        return 0U;
    }

    *vbus_v = s_vbus_latest;
    return 1U;
}
void FOC_Platform_PWMStart(void)
{
    uint32_t key = FOC_Platform_EnterCritical();
    if (!BSP_MotorSafety_Ready()) {
        if (!BSP_MotorSafety_Fault()) BSP_MotorSafety_Trip(1U);
        FOC_Platform_ExitCritical(key);
        return;
    }
    if (htim0.State == BSP_TIM_STATE_READY)
    {
        timer_event_software_generate(TIMER0, TIMER_EVENT_SRC_UPG);
        (void)BSP_TIM_PWM_Start(&htim0);
    }
    else if (htim0.State == BSP_TIM_STATE_RUNNING &&
             (TIMER_CCHP(TIMER0) & TIMER_CCHP_POEN) == 0U) {
        /* Load the newly written CCRs before enabling the gate. */
        timer_event_software_generate(TIMER0, TIMER_EVENT_SRC_UPG);
        timer_primary_output_config(TIMER0, ENABLE);
    }
    FOC_Platform_ExitCritical(key);
}
void FOC_Platform_PWMDisable(void) { BSP_MotorSafety_EmergencyOff(); }
void FOC_Platform_SafetyTrip(uint8_t code) { BSP_MotorSafety_Trip(code); }
uint8_t FOC_Platform_SafetyFault(void) { return BSP_MotorSafety_Fault(); }
uint32_t FOC_Platform_EnterCritical(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    return key;
}
void FOC_Platform_ExitCritical(uint32_t key) { __set_PRIMASK(key); }
void FOC_Platform_PWMSetDutyCycleTripleFloat(float duty_a,
                                              float duty_b,
                                              float duty_c)
{
    uint16_t duty_a_permille = FOC_Platform_DutyToPermille(duty_a);
    uint16_t duty_b_permille = FOC_Platform_DutyToPermille(duty_b);
    uint16_t duty_c_permille = FOC_Platform_DutyToPermille(duty_c);

    /* Power-stage wiring: physical A/B/C -> TIMER0 CH2/CH1/CH0. */
    BSP_MotorSafety_SetDuty3(
                               duty_c_permille,
                               duty_b_permille,
                               duty_a_permille);
}
