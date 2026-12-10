/* Compile the actual driver against deterministic register/library mocks. */
#include "mock.h"
#include "../../UserLib/AS5047P.c"
#include <stdio.h>

static uint16_t response(uint16_t raw)
{
    return raw | (Parity_bit_Calculate(raw) ? 0x8000U : 0U);
}

static void complete(uint16_t raw)
{
    s_dmaRx = raw;
    mock_dma_flags = DMA_INT_FLAG_FTF;
    DMA0_Channel1_IRQHandler();
}

int main(void)
{
    uint32_t sync_calls, sequence, starts;
    float angle;

    mock_reply[3] = response(100U);
    AS5047_Init();
    assert(AS5047_AngleValid && s_angleRaw == 100U);
    assert(AS5047_ANGLE_REGISTER == 0x3FFFU);
    assert(s_angleCommand == 0xFFFFU);
    assert(mock_sync_tx[2] == 0xFFFFU); /* initial sample also reads ANGLECOM */
    sync_calls = mock_sync_calls;
    mock_ipsr = 34U; /* ADC exception context */
    angle = AS5047_GetAngleF(0);
    assert(angle > 6.24f && angle < 6.25f);
    assert(mock_sync_calls == sync_calls); /* no blocking transfer in current loop */
    assert(mock_data == 0xFFFFU && mock_cs == 0U);
    assert(hspi0.State == BSP_SPI_STATE_BUSY_TX_RX);
    starts = mock_rx_enabled;
    (void)AS5047_GetAngleF(0);
    assert(mock_rx_enabled == starts); /* busy must not overwrite active DMA */
    assert(AS5047_ReadData(0, 1U) == AS5047_INVALID_DATA);
    assert(SPI_ReadWrite_OneByte(0, 0U) == AS5047_INVALID_DATA);
    assert(AS5047_WriteData(0, 0x16U, 0U) == AS5047_INVALID_DATA);
    assert(mock_cs == 0U); /* rejected access did not change CS */
    complete(response(999U)); /* stale command-frame result must be discarded */
    assert(mock_data == 0U && s_angleRaw == 100U);
    complete(response(200U));
    assert(s_angleRaw == 200U && AS5047_AngleSequence == 2U);
    assert(mock_cs && !s_busOwned && hspi0.State == BSP_SPI_STATE_READY);

    sequence = AS5047_AngleSequence;
    (void)AS5047_GetAngleF(0);
    complete(0U);
    complete(response(300U) ^ 0x8000U);
    assert(s_angleRaw == 200U && AS5047_AngleSequence == sequence);
    assert(s_clearError && AS5047_ErrorCount == 1U);
    (void)AS5047_GetAngleF(0);
    assert(mock_data == 0x4001U);
    complete(0U); /* ERRFL command */
    assert(mock_data == 0xFFFFU);
    complete(0U); /* ERRFL response discarded while sending angle command */
    assert(mock_data == 0U);
    complete(response(400U));
    assert(s_angleRaw == 400U && AS5047_AngleValid);

    /* An EF frame with correct parity must also be rejected. */
    sequence = AS5047_AngleSequence;
    (void)AS5047_GetAngleF(0);
    complete(0U);
    complete(response(AS5047_ERROR_BIT | 123U));
    assert(s_angleRaw == 400U && AS5047_AngleSequence == sequence);
    assert(s_clearError && AS5047_ErrorCount == 2U);
    (void)AS5047_GetAngleF(0);
    complete(0U);
    complete(0U);
    complete(response(400U));

    /* Thread-mode calibration still requests a fresh synchronous angle. */
    mock_ipsr = 0U;
    mock_reply_index = 0U;
    mock_reply[1] = response(500U);
    (void)AS5047_GetAngleF(0);
    assert(s_angleRaw == 500U && mock_sync_calls == sync_calls + 2U);
    assert(mock_sync_tx[0] == 0xFFFFU); /* synchronous calibration uses same angle */

    /* Lost DMA completion must not stall the high-priority loop. */
    mock_ipsr = 34U;
    (void)AS5047_GetAngleF(0);
    mock_dwt.CYCCNT += SystemCoreClock / 500U;
    (void)AS5047_GetAngleF(0);
    assert(!AS5047_AngleValid);
    assert(mock_sync_calls == sync_calls + 2U);
    mock_dma_flags = DMA_INT_FLAG_ERR;
    DMA0_Channel1_IRQHandler();
    assert(hspi0.State == BSP_SPI_STATE_ERROR && mock_cs && !s_busOwned);

    /* Error recovery only through explicit init; SPI BSY timeout is bounded. */
    mock_ipsr = 0U;
    mock_reply_index = 0U;
    mock_reply[1] = 0U;
    mock_reply[3] = response(100U);
    AS5047_Init();
    mock_ipsr = 34U;
    (void)AS5047_GetAngleF(0);
    mock_stat = SPI_STAT_TRANS;
    complete(0U);
    assert(!AS5047_AngleValid && hspi0.State == BSP_SPI_STATE_ERROR);

    puts("PASS: nonblocking ISR, two-frame sequence, bus ownership, parity recovery,");
    puts("      calibration freshness, stale data, DMA error, bounded BSY timeout");
    return 0;
}
