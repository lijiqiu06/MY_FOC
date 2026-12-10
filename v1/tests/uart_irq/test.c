/* Compile the actual UART BSP against deterministic register/library mocks. */
#include "mock.h"
#include "../../BSP/bsp_uart.c"

int main(void)
{
    static const uint8_t tx[] = {0x31U, 0x32U, 0x33U};
    uint8_t rx = 0U;

    assert(BSP_UART_Init(&huart1) == BSP_UART_OK);
    assert(huart1.Instance == USART2);
    assert((mock_clock_mask & (RCU_GPIOB | RCU_USART2)) ==
           (RCU_GPIOB | RCU_USART2));
    assert(mock_irq_enabled != 0U);
    assert(mock_dma_tx_enable_count == 0U);

    /* The unchanged DMA-named API must now send asynchronously via TBE/TC. */
    mock_flags = USART_FLAG_TBE | USART_FLAG_TC;
    assert(BSP_UART_Transmit_DMA(&huart1, tx, sizeof(tx)) == BSP_UART_OK);
    assert(huart1.gState == BSP_UART_STATE_BUSY_TX_DMA);
    assert((mock_interrupt_enable & USART_INT_TBE) != 0U);
    assert(mock_dma_tx_enable_count == 0U);

    BSP_UART_IRQHandler(&huart1);
    BSP_UART_IRQHandler(&huart1);
    BSP_UART_IRQHandler(&huart1);
    assert(mock_tx_length == sizeof(tx));
    assert(mock_tx_data[0] == tx[0]);
    assert(mock_tx_data[1] == tx[1]);
    assert(mock_tx_data[2] == tx[2]);
    assert(huart1.TxXferCount == 0U);
    assert((mock_interrupt_enable & USART_INT_TBE) == 0U);
    assert((mock_interrupt_enable & USART_INT_TC) != 0U);
    assert(huart1.gState == BSP_UART_STATE_BUSY_TX_DMA);

    mock_flags |= USART_FLAG_TC;
    BSP_UART_IRQHandler(&huart1);
    assert(huart1.gState == BSP_UART_STATE_READY);
    assert(huart1.pTxBuffPtr == 0);
    assert(huart1.TxXferSize == 0U);
    assert((mock_interrupt_enable & USART_INT_TC) == 0U);

    /* RX usage and one-byte completion semantics remain unchanged. */
    assert(BSP_UART_Receive_IT(&huart1, &rx, 1U) == BSP_UART_OK);
    mock_rx_data = 0xA5U;
    mock_flags |= USART_FLAG_RBNE;
    BSP_UART_IRQHandler(&huart1);
    assert(rx == 0xA5U);
    assert(huart1.RxState == BSP_UART_STATE_READY);
    assert(huart1.pRxBuffPtr == 0);

    /* Abort must cancel both TBE and TC phases and restore READY. */
    mock_flags = USART_FLAG_TBE;
    assert(BSP_UART_Transmit_DMA(&huart1, tx, sizeof(tx)) == BSP_UART_OK);
    assert(BSP_UART_AbortTransmit_DMA(&huart1) == BSP_UART_OK);
    assert(huart1.gState == BSP_UART_STATE_READY);
    assert(huart1.TxXferCount == 0U);
    assert((mock_interrupt_enable & (USART_INT_TBE | USART_INT_TC)) == 0U);

    return 0;
}
