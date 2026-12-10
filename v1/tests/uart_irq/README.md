# UART IRQ compatibility regression test

Run from the project root with MinGW GCC:

```powershell
gcc -std=c99 -Itests/uart_irq tests/uart_irq/test.c -o Objects/uart_irq_test.exe
.\Objects\uart_irq_test.exe
```

The test compiles the actual `BSP/bsp_uart.c` against host mocks. It verifies
that the existing `BSP_UART_Transmit_DMA()` API remains non-blocking while its
USART2 implementation uses TBE/TC interrupts instead of DMA0 Channel1. It also
checks PB10/PB11/USART2 initialization, receive-interrupt completion, abort
behavior, and that USART TX DMA is never enabled.

This avoids the fixed DMA0 Channel1 conflict between USART2_TX and the
AS5047P SPI0_RX transfer. Target timing and electrical behavior still require
an on-board UART loopback or USB-to-UART test at 115200-8-N-1.
