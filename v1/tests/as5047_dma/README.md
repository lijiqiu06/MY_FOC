# AS5047P DMA regression test

Run from the repository root with MinGW GCC:

```powershell
gcc -std=c99 -Wno-pointer-to-int-cast -Itests/as5047_dma -IBSP tests/as5047_dma/test.c -o Objects/as5047_dma_test.exe
.\Objects\as5047_dma_test.exe
```

The test compiles the actual `UserLib/AS5047P.c` against host register/library
mocks. It checks that interrupt-context angle reads never call the blocking SPI
transfer, that command/NOP frames have distinct CS transactions, and that DMA
completion publishes only valid responses. It also covers bus ownership, parity
and sensor EF errors, synchronous calibration, stale samples, DMA errors, and a
bounded SPI BSY timeout. These tests do not measure MCU execution time or physical
SPI timing. Mock headers belong only to the host test include path, not Keil.

Target implementation uses SPI0 RX / DMA0 CH1, one halfword per frame, priority 1.
FOC, startup sampling, and synchronous angle reads select ANGLECOM (0x3FFF),
whose read command including even parity is 0xFFFF. Hardware zero-position
programming still reads ANGLEUNC. DAEC compensates sensor dynamic delay, not
the extra sample age from the MCU-side asynchronous control pipeline.
The CPU writes each outgoing halfword; a TX DMA channel is unnecessary. ADC
priority 0 may preempt the DMA ISR, so the ADC ISR must never wait for DMA. Each
interrupt-context `AS5047_GetAngleF` call returns the most recent valid sample
and, if idle, launches a new two-frame read. At 20 kHz the normal sample latency
is about one control period, and can increase with interrupt contention. Failed
parity/EF responses retain the last good angle and schedule an ERRFL clear.
After 1 ms without a valid sample, the next angle call clears AngleValid.
Hardware faults require explicit reinitialization with control stopped.

On the board, verify CS/SCK timing and ADC ISR entry-to-exit duration with a logic
analyzer. A pin toggled once per ADC callback produces a 10 kHz square wave at
20 kHz callback rate. The full ISR must finish within 50 us. Observe
`AS5047_AngleSequence`, `AS5047_AngleValid`, and `AS5047_ErrorCount` while testing.
The current main-loop open-loop PWM experiment is retained; do not treat the
driver change as enabling closed-loop motor control.
