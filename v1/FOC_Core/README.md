# Current project's FOC core

This directory contains the core used by `Project.uvprojx`. It was copied from
HYWfoc with this project's verified fixes. The upstream license is retained in
`LICENSE`. The project builds entirely from its own APP, FOC_Core, BSP, Firmware
and UserLib directories. The Reference directory is for comparison only.

Board and motor overrides remain in `APP/FOC_Config/LS_Config`; the Keil include
order puts that directory before `FOC_Core/include`. Those override headers load
defaults directly from this directory. Make future core changes here.

Keep the existing layer boundaries: L1 owns the private motor aggregate, L2
implements control/runtime/protocol logic, and L3 exposes platform abstractions.
The board adapter in `APP/foc_platform_api.c` implements the platform interface
without depending on L1 or accessing private motor state.

The current board configuration starts in speed-only mode with a positive
500 mechanical rad/s target (about 4775 rpm). Its fixed encoder feedback uses
the FULL region, whose speed-reference limit is overridden to 500 rad/s in
`APP/FOC_Config/LS_Config/foc_cfg_init_values.h`. The board's
`foc_compile_limits.h` permits runtime speed commands from -500 to +500 rad/s.
The board's HIGH/FULL ramp override is currently 50 rad/s^2, which reaches the
500 rad/s reference in approximately 10 seconds;
available bus voltage, motor characteristics and load determine the actual
attainable speed. These are configuration values, not a hardware speed rating.

`FOC_App_Loop` prints mechanical encoder speed once per second as
`speed: 123.45 rad/s (1178.9 rpm), run=1, fault=0`. Its direction convention
matches the speed controller. Formatting and UART transmission run only in
main context and use the continuous cycle counter for pacing. If a fault or
disabled control path stops feedback updates, the report says `unavailable`
with run/fault status instead of displaying a cached speed as current data.

The phase-voltage convention is amplitude invariant throughout Clarke/Park and
SVPWM. Active-vector dwell times use `sqrt(3) * Vphase / Vdc`; the circular voltage
limit for a symmetric maximum duty `D` is `Vdc * (2*D-1) / sqrt(3)`. The earlier
modulator omitted sqrt(3), so reconstructed phase voltage was only 0.577 times
the claimed applied voltage. The PWM reconstruction regression checks actual
duties against the applied vector over all sectors and the sampling duty limit.

The outer loop owns the pending `ctrl.iq_target`. The current ISR consumes the
published `ctrl_ref.iq_target` through an explicit current-loop argument and
must not write it back to the pending field. Source-switch PID synchronization
also consumes the published reference.

Closed-loop current control regulates both axes: Iq follows the published torque
reference, while Id follows zero using an independent per-motor PID state.
Both axes share the current PID tuning values; their integrals are separate.
Stop/rebuild and open-current transitions reset the d-axis state, and source
switches prime both current controllers. The applied dq vector remains subject
to the existing voltage/duty circle cap. Do not replace Id regulation with Ud=0:
rotating-frame coupling can produce a large Id even when commanded Ud is zero.
The `run_d_axis.ps1` synthetic coupled-plant regression checks that behavior;
it is not a model of the actual motor or a hardware speed prediction.

The shared DWT counter runs continuously: enabling scheduler timing must not
reset the encoder driver's timestamp base. Startup stack allocation is 4096
bytes to cover nested main/control/current-ISR execution; the validated debug
build measured up to 1224 bytes. Keep the current-reference and timebase
regressions under `diagnostics/foc_startup_probe` when modifying these paths.
