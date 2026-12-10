void FOC_Platform_EnableCycleCounter(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    /* RuntimeInit and AS5047P already use this free-running timebase. The
     * scheduler calls this on its first tick, after encoder sampling starts.
     * Resetting CYCCNT here makes fresh encoder timestamps appear expired. */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
uint32_t FOC_Platform_ReadCycleCounter(void)
{
    return DWT->CYCCNT;
}
