static uint32_t BSP_TIM_DutyToCompare(
    const BSP_TIM_HandleTypeDef *htim,
    uint16_t DutyPermille)
{
    uint32_t periodCounts;

    periodCounts = htim->Init.Period + 1UL;

    return (periodCounts * (uint32_t)DutyPermille + 500UL) /
           1000UL;
}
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
     * ??????????????CCR???????????
     * ???????PWM??????????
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
