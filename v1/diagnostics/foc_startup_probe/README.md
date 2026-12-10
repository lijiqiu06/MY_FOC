# FOC startup diagnostic

Current workspace state (2026-10-09): restored to the symmetric speed anti-windup fix, including the original Iq limit +/-3 A and speed Ki=0. The later current-safety fixes and startup bypass diagnostics were rolled back at the user's request. See [rollback_status.md](rollback_status.md). Historical safety harnesses target the reverted code. The default run.ps1 now runs only the seven compatible baseline scenarios, including an actual-configuration assertion for +/-3 A and Ki=0.

Run from the current project root:

```powershell
.\diagnostics\foc_startup_probe\run.ps1
```

This builds the real HYWfoc core with MinGW GCC and this project's actual
`APP/FOC_Config` overrides. Only the platform API is mocked. The harness does
not modify the Keil project or production sources. Each scenario runs in a
fresh process. The private application state is visible because the diagnostic
translation unit includes the real `foc_app.c`.

Scenarios:

- `stationary`: encoder reads succeed, VBUS is 14.8 V, but the mechanical angle
  does not change during calibration. Real direction detection fails, the MOTOR
  initialization check fails, and subsequent PWM callbacks set zero output.
  Startup still prints `true vbus 14.80 V`.
- `following`: an idealized rotor follows the calibration field with 7 pole
  pairs. Initialization succeeds and simulated control callbacks produce a
  nonzero q-axis voltage. This is a positive control for the diagnostic, not a
  torque/dynamics simulation.
- `encoder-fault`: after successful startup, angle reads fail. The real
  application latches an encoder fault and sets zero output.
- `speed-report`: actual app-loop reporting converts measured mechanical speed
  to rad/s and rpm (including a negative value below 1 rad/s), prints only once
  per second, rejects cached speed after a real encoder fault is latched, and
  keeps reporting across the cycle counter wrap. This tests reporting behavior,
  not encoder accuracy or physical motor speed.

For a red-capable check that requires startup to succeed:

```powershell
.\diagnostics\foc_startup_probe\probe.exe stationary require-running
```

It exits with code 2 and prints `FAIL: motor control did not start despite valid
encoder and VBUS inputs`. This reproduces the software stop mechanism under an
explicit stationary-rotor condition. It does **not** prove that the real rotor
fails to track at 0.5 V, validate MCU interrupt timing, validate DMA transactions,
or establish which fault actually occurs on the user's board. Confirm with the
complete power-on UART log.

The GCC warning in `foc_protocol_parser.c` is the existing unreachable switch
statement, also reported by the saved Keil build log.

## Comparison findings

- Known-working `APP/main.c` calls `FOC_Init` and `Zero_Angle_Get`, then runs the
  legacy current/speed loops. Current `APP/main.c` calls `FOC_App_Init/Start` and
  runs HYWfoc instead; `APP/FOC.c` is not compiled by the current Keil project.
- Working alignment voltage: `GET_ZERO_UQ = 1.5 V`. Current alignment voltage is
  configured directly by `FOC_CALIB_ALIGN_VOLTAGE_V` and is `0.5 V`.
- The working implementation only records the encoder zero; it does not require
  successful direction estimation. Current direction starts undefined, so
  HYWfoc must observe mechanical movement to complete startup.
- Working encoder validity guard is commented out in the current-conversion
  callback. Current platform adapter rejects `AS5047_AngleValid == 0`, and the
  core's sensor fault threshold is one failed scheduled control check.
- Both PWM mappings are physical A/B/C -> TIMER0 CH2/CH1/CH0. Current signs and
  scale match the working implementation; HYWfoc also calibrates zero offsets.
- The working speed target is the `speed_set = 200 rad/s` variable in `main.c`.
  The current target is 20 rad/s from the override header. `MOTORCONFIG.h` is not
  the active HYWfoc configuration.
- Before these diagnostic/fix changes, both projects' Firmware files and HYWfoc
  core files matched by hash (266 files compared). The working project has the
  same original core on disk but does not use it.

The first board-specific item to confirm is `checks failed [MOTOR]` with
`direction 0`. If present, a minimal next experiment is changing the active
alignment ratio to `0.125f` (12 V * 0.125 = the working 1.5 V), then comparing
startup logs. No production configuration has been changed by this diagnostic.
If initialization passes, inspect the subsequent `fault:` line instead.
The sections below record later observations that supersede this initial hypothesis.

## Follow-up: initialization passed on the user's board

The supplied board log reports `init: all checks passed` and `true vbus 14.85 V`.
This rules out initialization failure for that run; raising calibration voltage
is not justified by this log.

A separate integration error was reproduced at the first scheduler tick:
`ControlScheduler_EnableDWT` calls the board's `FOC_Platform_EnableCycleCounter`,
which reset `DWT->CYCCNT` even though the AS5047P driver had already timestamped
samples using that counter. An ADC preemption after the reset makes a fresh
sample appear more than 1 ms old. If the scheduled control check observes that
invalid sample before DMA refreshes it, the one-check sensor fault threshold
latches an encoder fault. This is an interrupt-order-dependent failure path,
not proof of the actual fault on the user's board.

The board adapter now enables the counter without resetting it. Verify with:

```powershell
.\diagnostics\foc_startup_probe\run_clock.ps1
```

This extracts the two counter functions verbatim from the board adapter and
compiles them with the real scheduler and encoder driver, reusing existing
register mocks. Before the fix the fresh sample became invalid (`encoder_valid=0`)
and the assertion failed; after the fix it remains valid. No gains, current
limits, targets, fault thresholds or calibration parameters were changed.

The user subsequently confirmed that no `fault:` lines follow startup and the
motor remains stationary after more than five seconds. The timebase correction
therefore remains a verified integration fix, not a confirmed explanation of
that board run. A temporary board diagnostic is now compiled into the app:

- `starting control` before `FOC_App_Start` and `control started` after it;
- a `[DEBUG-foc]` line normally once per second from the main loop;
- `dt_ms`: actual interval covered by the delta counts;
- `adc` / `tick` / `pwm`: enabled ADC callbacks, 1 ms callbacks and duty writes
  during that interval (normally approximately 20000 / 1000 / 20000 per second
  after the control loop starts);
- `adc_max_cycles`: maximum observed FOC ADC callback duration, including any
  higher-priority preemption during that callback, but excluding the BSP ISR
  prologue/epilogue. At the configured 120 MHz, 6000 cycles is 50 us. A callback
  at or above that value already consumes the entire 20 kHz period;
- `enc` / `seq` / `err`: AS5047P validity, cumulative sequence and error count;
- `duty`: logical A/B/C duties in permille.

If UART output stops, inspect `g_foc_platform_diag` in the debugger; its
`main_polls`, `adc_callbacks`, `tick_callbacks` and `adc_max_cycles` do not depend
on successful UART reporting. Also inspect `s_timTickMs` and the application's
`motor.state.current_loop_ready` to distinguish interrupt starvation from a
disabled control loop. The counters are observational and main-loop reports
are approximate snapshots. They do not change a control target.

This instrumentation is intentionally temporary and all its UART messages use
the `[DEBUG-foc]` prefix. Remove the diagnostic header, main-loop calls and
counter/reporting additions after the hardware failure is identified; retain
the counter-continuity fix and its regression check.

## Board trace: PWM and encoder updates stop after about one second

The next board trace showed ADC callbacks and tick callbacks continuing near
20000/1000 per second. PWM writes dropped from 19993 to 23 and then zero; encoder
sequence froze at 12757, with zero reported encoder errors. Duties stayed at
500/500/500. These counters demonstrate that IRQ delivery continues while the
actual control/sample path stops; `enc=1` alone does not prove fresh samples
because the driver only checks age when its angle-read API is called.

A deterministic preemption test reproduced a separate target-ownership bug:
the outer loop computed Iq=0.002 A, then a real PWM callback between RunCycle
and PublishControlRef replaced it with the old snapshot's zero target. The
published target became zero, despite valid sensors and successful startup.
The current-loop API now accepts the published Iq explicitly and does not write
it back into the outer loop's pending field. Source-switch PID synchronization
also uses the published reference. Test `preemption` now retains 0.002 A.

The existing 1024-byte startup stack was also below a conservative 1816-byte
budget derived from the ARM linker's main/control/PWM call chains plus callback
bridges and extended exception frames. Stack is now 4096 bytes. This is a
static-budget finding, not proof that the recorded board run overflowed. The
diagnostic fills unused stack space at entry to main and reports the observed
pattern high-water mark as `stack=used/4096`; static UART line buffers reduce
the diagnostic's own stack demand.

An additional `[DEBUG-foc-state]` line reports actual application gates and
published control values: run/fault/enabled/phase/ready, active source/valid,
ADC/encoder validity, published Iq in mA, measured Iq in mA, Uq in mV, and ramped
speed reference in mrad/s. It is emitted in the main loop through an L1 reporting
entry point, so the board adapter does not access the private motor aggregate.
These observational fields are not an atomic cross-ISR snapshot.

Verification commands:

```powershell
.\diagnostics\foc_startup_probe\run.ps1
.\diagnostics\foc_startup_probe\run_current.ps1
.\diagnostics\foc_startup_probe\run_clock.ps1
.\diagnostics\foc_startup_probe\check_stack.ps1
```

The current-reference tests exercise PID without soft switching, all soft-switch
branches, and the PID-disabled resistance model with an explicit target that
differs from the pending outer-loop target. Keil full rebuild completed with
0 errors and the same four pre-existing warnings. Board verification of motion,
continued sample/PWM updates and actual stack/timing margins remains outstanding.

When removing temporary instrumentation, also remove
`FOC_App_WriteControlDiagnostics` and its declaration/call, the stack fill/report
code, and the diagnostic-only `Stack_Mem` export. Keep the 4 KB stack allocation
and the Iq reference ownership changes.

## Hardware validation and cleanup

The user subsequently supplied nine seconds of uninterrupted control output and
confirmed that the motor rotates continuously and smoothly. PWM writes remained
near 20000/s, encoder sequence increased about 10000/s, and run/enabled/ready/
source-valid/ADC-valid/encoder-valid remained 1 with fault=0. The maximum measured
ADC callback duration was 4482 cycles (37.35 us at 120 MHz). This measurement
excludes BSP ISR overhead and is not a complete interrupt timing guarantee.

Observed stack high-water usage was 1192 bytes, rising to 1224 bytes, above the
original 1024-byte allocation. It establishes insufficient stack space for the
validated workload; the instrumentation can contribute to that usage. Because
the stack and Iq fixes were verified together on hardware, the precise memory
corruption in the original firmware and each fix's individual hardware effect
were not measured separately. The real-code Iq preemption regression independently
proved the target overwrite and its correction.

All temporary diagnostic counters, tagged logs, stack pattern fill/scan,
diagnostic-only Stack_Mem export and the L1 reporting entry point were removed
after the user's confirmation. The 4096-byte stack, explicit published current
reference, source-switch reference synchronization and continuous cycle counter
remain. No tuning changes were made during this cleanup.

`board-verified-debug.axf` preserves the exact diagnostic build validated on the
board. `Objects/Project.axf` is the rebuilt production version after diagnostic
removal; it has host regression/build verification, while the user's reported
hardware result applies to the preserved diagnostic build.

## Project independence

The active core is now `FOC_Core/include` and `FOC_Core/src` under the current
project root. Keil project/options, editor paths, board override headers and
all probe scripts/includes use those local files. The Reference clone is no
longer an input to production compilation or these regression checks. The
local core retains the fixes validated above and its upstream license.

After migration and diagnostic cleanup, Keil full rebuild produced 0 errors and
the same four existing warnings (Code=42424, RO-data=16196, RW-data=284,
ZI-data=7884). All 80 project source entries and 8 include paths resolved without
Reference inputs, and generated compiler `.d` dependencies contained no Reference
path. All 78 copied core source/header files matched the fixed core byte for byte.
The four startup/preemption scenarios, three current-reference configurations,
encoder-timebase check and 4096/1816-byte stack-budget check passed using only
the local core. Hardware validation of this final rebuilt artifact has not been
performed by the agent.

## High-speed plateau follow-up

The user's next board log passed initialization and accelerated from 10.55 to
371.03 mechanical rad/s over about 47 one-second reports with run=1, fault=0.
This is not a fault-stop trace. The same motor, supply voltage and load were
confirmed for a sensorless ESC comparison reporting about 10000 rpm. No motor
KV, bench current-limit reading or drive voltage/current telemetry was provided.
The configured target is 500 rad/s (4775 rpm), with a 10 rad/s^2 ramp, so the
supplied trace does not yet cover the fully settled target after 50 seconds.

An independent real-code PWM reconstruction check found a normalization error:
requesting 1 V produced about 0.577 V, with worst vector error 0.422858 V. The
old working modulator includes the missing sqrt(3) dwell-time factor. It is now
restored, and the duty-limit-to-phase-voltage conversion is adjusted by 1/sqrt(3)
to retain the existing low-side sampling margin. This corrects voltage units;
it does not establish that this was the sole cause of the board's speed plateau.

```powershell
.\diagnostics\foc_startup_probe\run_pwm.ps1
```

The same check after the fix has 0.000702 V worst error for a 1 V request and
0.005040 V worst applied-vector error over 720 cases, with duties approximately
0.08..0.92. At 14.8 V the phase-voltage circle limit is approximately 7.18 V.
The original modulator at the configured 12 V command could only produce about
6.93 V, so the normalization fix does not imply a sqrt(3) increase in maximum
voltage at this configuration. PID voltage saturation and the 3 A Iq target
limit remain distinct possible limits on actual speed. No gains, speed target,
nominal current target limit or duty cap were increased.

The one-second speed report now also emits a temporary `[DEBUG-speed-limit]`
line: ramped reference in mrad/s, published/measured/limited Iq in mA, commanded
and applied Uq in mV, and filtered VBUS in mV. Values are observational snapshots,
not atomic across interrupts. Remove this drive line and its buffer after the
hardware speed limitation is identified; keep the requested speed telemetry.
`before-pwm-normalization.axf` preserves the prior speed-report firmware for
comparison. Hardware verification of the corrected modulator remains pending.

Startup's `duty max` also now prints the actual configured SVPWM duty cap (0.92),
instead of the unrelated nominal phase-command/bus ratio (previously 12/14.8,
about 0.81). The duty cap itself is unchanged.

## Supply CC and undervoltage confirmed

The next supplied board trace is saved as `board-current-limit-3A.txt`. The motor
accelerated to 440.06 rad/s (4202.3 rpm), with a ramped reference of 450.198 rad/s,
then printed `FAULT UV`. The user observed the bench supply entering its 3 A CC
mode, confirming a supply-limited undervoltage stop rather than a software
overcurrent trip. The last one-second VBUS snapshot was still about 14.45 V;
the later UV event was caught by the 1 kHz control check and can occur between
printed snapshots. The threshold remains 8 V.

Iq references frequently hit both +/-3 A, most instantaneous measured Iq values
were near zero, and one measured point was 13.387 A. A one-second cross-ISR report
cannot distinguish real phase-current spikes from bad sampling, nor do its speed
and reference fields necessarily represent the same control instant. The 3 A
Iq reference limit is neither a hard actual phase-current protection nor an
equivalent 3 A DC supply-current limit. The resistance placeholder comment was
corrected to remove the earlier misleading bench-limit implication; its value
and all gains/targets remain unchanged in this diagnostic update.

The board adapter now stamps TIMER0's counter, count direction and logical
A/B/C CCRs at entry to the ADC callback, before computing the next PWM duty.
Main prints them and a recent seqlock-protected raw U/V ADC pair once per second
as `[DEBUG-current-sample]`. Counter position includes ADC conversion and ISR
entry latency; raw ADC and timer values are approximate observations from
potentially adjacent PWM cycles. This targets the prediction that low-side
shunt sampling occurs outside a valid conduction window. It does not establish
that prediction as true, change the ADC trigger or increase the supply limit.

Remove `APP/foc_platform_diag.h`, its main call, the ADC register stamps, report
function and timer initialization once current-feedback validity is established.
Keil build completed with 0 errors and the four existing warnings; the 4 KB
stack continues to cover the existing static budget. Board verification of
sampling timing and the vibration cause remains pending.

## ADC phase follow-up at 200 rad/s

The next board trace is saved as `board-current-sample-bottom.txt`. The user
changed the default target to 200 rad/s; it reaches approximately 193..205 rad/s
and continues running without a fault, with VBUS about 14.83..14.85 V. U/V raw
ADC values remain approximately 2042..2050, despite nonzero rotating drive.
Every observed ADC callback has CNT=342..347 and DIR=up, versus phase CCRs about
1200..1800 and ARR=2999. ADC conversion/IRQ latency is included in this stamp,
so the actual update trigger is earlier, at the counter bottom. For PWM0 with
active-high complementary outputs, this is the high-side-on interval: low-side
shunts cannot provide the phase-current feedback expected by this control loop.
This strongly supports incorrect sampling phase; it does not yet prove that
all mechanical vibration is caused by this fault or exclude channel/sign issues.

The real `BSP_TIM_PWM_Init` is executed by a host probe with recorded peripheral
calls and the vendor timer header. The ADC edge model reproduces the measured
bottom update event, then checks one rising edge per full center-aligned period
and acquisition inside the all-low-side window at the configured maximum duty.

```powershell
.\diagnostics\foc_startup_probe\run_sampling.ps1
```

Before the change:
`trigger_phase=0 ARR=2999 max_CCR=2760 edges/period=1 dead_ticks=60`, then
`FAIL: ADC acquisition is outside the settled all-low-side conduction window`.
After the change: `trigger_phase=2970`, followed by PASS. The actual timer
initializer now configures unused CH3 as internal PWM1, CCR=99% of period counts,
and routes O3CPRE to TRGO. CH3 physical output remains disabled. Only the ascent
edge starts ADC conversion; the descent edge is falling. RCR=1 and the existing
three PWM0 channels, polarity, GPIOs, dead time and CCR preload remain unchanged.
ADC0 still uses TIMER0_TRGO to start the dual inserted conversion.

At maximum CCR=2760, the trigger is 210 timer ticks (1.75 us) after the last
high-side turn-off, including 0.5 us dead time. The 13.5-clock acquisition at
20 MHz occupies 81 timer ticks (0.675 us), ending while the low-side gates are
still on after the counter peak. The host test reserves 1 us for amplifier
settling after dead time; this is a timing budget, not measured hardware data.
ADC conversion does not need the shunt voltage to remain valid after the hold
phase. IRQ counter readings after the fix should be on the descending half,
typically around 2600..2800 at the latency seen in the supplied trace. The IRQ
stamp is not itself the sample/hold point.

The host probe validates digital configuration/timing, not current amplitude,
amplifier settling, sign or motor vibration. Board verification is still
required. Keep the user's target 200 rad/s, gains and bench 3 A setting for the
first comparison. Check that raw U/V respond to rotation, measured Iq ceases to
stay near zero, and vibration/supply demand improve before raising speed.
`before-adc-phase-fix.axf` preserves the prior sampling diagnostic firmware.
Temporary `[DEBUG-...]` instrumentation is retained for this comparison and
must be removed after actual feedback validity and the vibration cause are
established; normal speed output is a requested feature and should remain.

Keil full rebuild: 0 errors, the four existing warnings. The real PWM voltage
reconstruction check and the 4096/1816-byte stack-budget check pass. The generic
core sample-offset setter remains a documented no-op for this fixed board
trigger; `BSP_TIM_ADC_TRIGGER_PERMILLE` owns its phase, not the core's 48% default.

Timer PWM1 and O3CPRE TRGO semantics were checked against the vendor manual:
https://www.gd32mcu.com/data/documents/userManual/GD32F30x_User_Manual_Rev2.9.pdf

## Board confirms the new sampling phase

The follow-up trace is saved as `board-current-sample-top.txt`. All 35 recorded
ADC callbacks have down=1 and CNT=2680..2685, consistent with the predicted
post-conversion/IRQ position after the CH3 ascent trigger near ARR. Raw U/V
now move substantially away from the zero-current midpoint, and reported Iq
is no longer pinned near zero. This verifies the trigger change on hardware
and supports the original low-side-window diagnosis. It does not independently
calibrate current magnitude, validate current-channel phase/sign or establish
that the motor's vibration has been eliminated.

For the 15 speed/drive report pairs with reference=200000 mrad/s, printed speed
ranges 187.91..199.42 rad/s (mean 194.369), measured Iq 0.373..2.320 A, target Iq
0.308..2.992 A, and VBUS 14.835..14.843 V. The final unpaired speed is 195.58
rad/s. Every running status remains run=1/fault=0; no undervoltage stop occurs
in this supplied trace. These are sparse cross-ISR observations, not waveform
or synchronized target/current error measurements. Some raw channel deviations
would correspond to larger phase currents under the existing scale; they must
not be equated with the bench DC current or dismissed merely because reported
Iq is smaller.

The active default speed remains the user's diagnostic 200 rad/s. Speed PID
Kp=0.2 and Ki=0 provide proportional control, which can require a nonzero speed
error for sustained torque. This can explain a small steady speed deficit,
but speed noise and current-loop behavior are still possible contributors.
No PID gains, current limits, target or additional control behavior were changed
in this follow-up. The user was asked for actual vibration change and bench
current/CC observation before further tuning or raising speed. Existing debug
telemetry remains while these physical outcomes/current validity are unresolved.

The user then confirmed less vibration and approximately 170 mA bench DC
current at 200 rad/s, 30..50 mA below the preceding version. Together with the
timer stamps and restored current feedback, this supports the sampling-phase
fix as an effective correction on the actual board. This observation verifies
the 200 rad/s comparison; operation at 500 rad/s still needs hardware validation.
No current-scale calibration or conclusion about every remaining ripple is
implied by the lower supply current.

After this confirmation, both temporary debug lines, the board timing stamps,
main-loop sampling reporter and its header were removed. Normal once-per-second
speed/fault telemetry and the corrected CH3 trigger remain. No `[DEBUG-...]`
instrumentation remains in APP or FOC_Core. `board-verified-adc-phase-debug.axf`
preserves the exact instrumented image used for the user's confirmation.
Regression tests and captured logs stay under diagnostics rather than entering
the firmware project. Target=200 rad/s, PID gains and protection thresholds
remain as configured by the user.

The clean full Keil rebuild has 0 errors and the four existing warnings.
Real-core startup, encoder fault-stop, ISR preemption and speed-report checks,
the real BSP sampling-window probe and the 4096/1816-byte stack-budget check
all pass. Generated compiler dependencies still contain no Reference path.
The clean image is `Objects/Project.axf`; the agent has not flashed it.

## 500 rad/s command plateaus near 280 rad/s

The user manually set target=500 rad/s and HIGH/FULL ramp=50 rad/s^2. The next
21 one-second speed reports reach about 273..288 rad/s and remain there with
run=1/fault=0, including isolated lower readings (184.08 and 216.67 rad/s).
The user confirms 14.8 V and 0.4..0.5 A at the bench, no 3 A CC event and no
increased vibration versus the 200 rad/s test. This is a running speed plateau,
not the previous supply-undervoltage stop. A bench DC reading alone cannot
establish available phase/Iq current or exclude the software Iq target clamp.

The current configuration computes Iq limit from 12 V / 4 ohm = 3 A. With
speed Kp=0.2, Ki=0 and speed error approximately 220 rad/s, proportional demand
is 44 A before clamping. Raising speed Ki alone cannot raise this output limit.
The actual PWM voltage circle cap remains approximately 7.18 V at 14.8 V.
Ranked predictions for the next hardware capture:

1. Iq constraint: published target stays at 3 A; measured Iq approaches it while
   Uq remains below the PWM voltage cap. This does not independently validate
   current scaling, phase alignment or explain why that torque is insufficient.
2. Voltage constraint: applied Uq approaches its circle cap and differs from
   the larger command. Confirm voltage utilization before changing limits.
3. Current/angle/control issue: Iq fails to track its target, or sustained large
   Id accompanies the plateau. Current sign/phase, rotor angle and the existing
   q-only current controller (Ud=0, no Id regulator) then need investigation.

The board motor plateau cannot be reproduced with the host's calibration-only
mock, which has no physical motor dynamics. Its diagnosis still requires the
user's board captures. No speed/PID/duty/current limits were changed. A temporary
one-second `[DEBUG-speed-limit]` report has been added for ref, target/measured
Iq, Id, Iq limit, commanded/applied/limited Uq, filtered VBUS and current-loop
cycles. All currents are mA, voltages mV and reference mrad/s. These are sparse
observations, not RMS values. Id is computed in main from a matched fast-current
alpha/beta/angle group. A sequence counter brackets the real PWM control update;
main retries at most four times and uses barriers to avoid mixed current/angle
samples. Outer-loop reference and VBUS are separate observational values. No
UART formatting or extra trigonometry is performed in the ISR. The diagnostic
is enabled only for the current two-ISR configuration.

The real-core `drive-report` scenario first failed because no drive telemetry
was emitted. After adding it, it verifies units/limits/Id and injects a real PWM
update during the main copy to require a coherent retry. It also checks pacing
and suppression after a fault. This verifies instrumentation, not the motor's
speed plateau. The five prior real-core checks, real BSP sampling-window check
and 4096/1816-byte stack-budget check pass. Keil full rebuild has 0 errors and
the four existing warnings, with no Reference compiler dependency.

`before-high-speed-limit-probe.axf` preserves the preceding clean image; it was
built at the earlier configuration, before the user's new speed/ramp edits.
The new `Objects/Project.axf` contains the user's 500 rad/s / 50 rad/s^2 settings
and the temporary plateau telemetry. Once the actual limitation is verified,
remove the drive report, its sequence counter/barriers and temporary test
scenario; retain normal speed telemetry and the validated CH3 ADC trigger.

## Large Id under q-only current control

The next board trace reaches a fully ramped 500 rad/s reference but remains at
about 267..276 rad/s. Published Iq stays at 3 A. Applied/commanded Uq are equal
at roughly 2.1..2.7 V, below the 7.177 V duty/voltage circle cap. VBUS stays
near 14.79 V and the measured current-loop execution time is 3820..4242 cycles
at 120 MHz. Several representative recorded observations are:

| Speed rad/s | Ref rad/s | Iq target A | Iq measured A | Id measured A | Uq V |
| --- | --- | --- | --- | --- | --- |
| 274.20 | 300.300 | 3.000 | 0.599 | 17.081 | 2.542 |
| 276.12 | 400.275 | 3.000 | -0.926 | 23.028 | 2.712 |
| 272.28 | 500.000 | 3.000 | 2.301 | 13.879 | 2.384 |
| 275.16 | 500.000 | 3.000 | 3.190 | 21.313 | 2.292 |

The code was only computing/reporting Iq and forcing Ud=0; the Park transform's
Id result was discarded. A zero d-axis voltage is not zero d-axis current in
a rotating coupled plant. This is a confirmed missing control function, with
the supplied Id trace strongly supporting it as a contributor to the plateau.
The numerical magnitude still relies on the board's current scaling and angle
calibration. The trace alone cannot prove every reported ampere is accurate or
that adding an Id controller suffices to achieve 500 rad/s on the actual motor.

```powershell
.\diagnostics\foc_startup_probe\run_d_axis.ps1
```

This executes the real current controller with a synthetic rotating-frame
RL/BEMF plant at positive/negative speed and target current. The model constants
are not identified motor parameters and it does not predict attainable speed.
Before the fix at electrical speed 1900 rad/s and target Iq=3 A, mean Id=22.807 A,
mean Iq=3.000 A, Ud=0 V and Uq=2.428 V: FAIL. After the fix, mean Id approximately
0 A, mean Iq=3.000 A, Ud=-0.228 V and Uq=0.695 V: PASS. The lower-speed and reverse
cases also pass. This locks down the missing d-axis feedback behavior, rather
than claiming a simulated reproduction of the board's speed limit.

The controller now has an independent per-motor d-axis PID with reference zero,
using the same configurable current gains and voltage bounds as the q axis.
One existing Park transform supplies both currents. The new d-axis integral is
reset on full stop, startup/rebuild, and open-current transitions; source-change
PID priming includes Ud/Id. Shared current PID tuning commands update both axes.
Startup and reinitialization configuration calls initialize both controllers.
The per-motor state member is appended without reordering existing members, and
the control runtime gains an Id measurement field; this requires a full rebuild.
No speed, ramp, existing gains, Iq target limit, voltage/duty cap, ADC trigger or
undervoltage threshold was changed. No unmeasured R/L feed-forward or field
weakening was introduced.

The diagnostic now reports Id used by the controller and both commanded/applied
Ud. Its `dq_limit_mV` is a total vector magnitude cap, not an independent Uq cap
when Ud is nonzero. Output formatting remains in main, with the versioned fast
snapshot. Keep diagnostics until hardware verifies reduced Id and speed response.
The user should retain the bench 3 A setting; a short comparison at a lower
target can verify the new axis before continuing to 500 rad/s. Avoid prolonged
operation if the displayed Id remains in the tens of amperes.

The real-core startup, fault-stop (including d-integral reset), rebuild,
preemption and telemetry checks pass. The three current-reference mode checks,
d/q coupling model, PWM voltage reconstruction and BSP sampling-window check
pass. Keil full rebuild: 0 errors, four existing warnings. Stack budget becomes
1824 bytes versus the configured 4096 bytes. Compiler dependencies contain no
Reference path. Hardware execution time and the new Id behavior are pending
the user's board capture. `before-d-axis-control.axf` retains the prior diagnostic
image. The new firmware is `Objects/Project.axf`; the agent has not flashed it.

The dual-axis/zero-Id control structure was checked against Microchip's FOC
documentation: https://onlinedocs.microchip.com/oxy/GUID-AC0E172C-9656-4397-A490-08DF807DE2E8-en-US-2/GUID-05D1923E-E970-4AEB-AB5E-38B1CCB1B9E0.html

## Board feedback after adding the d-axis controller

`board-d-axis-500.txt` captures the user's next test ("better"). All 23 reports
have run=1 and fault=0. After the ramp reaches 500 rad/s, the 14 speed snapshots
range from 473.62 to 513.88 rad/s, with a snapshot mean of 494.16 rad/s. This
removes the previous roughly 280 rad/s plateau under this test's conditions.

The steady Id snapshots range from -4.451 to +3.373 A, compared with the earlier
sustained positive 14..23 A observations. They do not establish Id RMS or prove
that the instantaneous current remains close to zero throughout operation.
The applied d/q voltage vector peaks at about 3.91 V among the captured samples,
below the 7.177 V cap, with commanded and applied voltages equal. VBUS remains
about 14.82..14.83 V. Current-loop cycle snapshots peak at 4466 (37.22 us at
120 MHz), below the 50 us PWM period; these are not a worst-case timing bound.

Speed/current ripple remains. Sparse one-second snapshots cannot distinguish
physical speed oscillation from speed-estimate noise. Hardware supply current
and vibration feedback are still needed before selecting further tuning.
Keep the tagged drive telemetry while investigating that residual behavior.
No control parameters or firmware source were changed for this feedback; the
user's current settings, including any independently edited speed cap, remain.

## Symmetric speed-loop integral anti-windup

The speed PID previously allowed saturated integration only when Ki*error<0,
regardless of which output limit was exceeded. At negative saturation this both
allowed further negative accumulation and blocked positive recovery. The fix
checks the exceeded limit: above the upper limit only a negative integral
increment is allowed, and below the lower limit only a positive increment is
allowed. Unsaturated integration, integral/output limits and output calculation
order are unchanged.

The `speed-antiwindup` scenario in `run.ps1` calls the public
`FOC_SpeedOuterLoopStep` with real PID code. Before the fix, negative saturation
with integral=-4 and error=-1 accumulated to -4.001 instead of holding; error=+1
left it at -4 instead of unwinding to -3.999. The repeated recovery case also
failed. After the fix, all these cases pass, together with positive saturation,
unsaturated integration, limit boundaries and Ki=0 behavior. All six existing
startup/preemption/fault/telemetry scenarios also pass. No extra firmware debug
instrumentation was added for this correction; prior motor-ripple telemetry is
still retained for that ongoing investigation.

Keil full rebuild (`keil-speed-antiwindup.log`) reports 0 errors and the same four
existing warnings. Compiler dependency files still have no Reference path.
`Objects/Project.axf` is rebuilt using the user's current target of 700 rad/s;
this correction did not change that target or the current Kp=0.2, Ki=0 settings.
The board has not been flashed by the agent. Ki remains disabled until the user
chooses to change it; the host checks validate integral logic, not motor tuning.

## Stops under an applied load at a 700 rad/s reference

`board-load-stop.txt` is the subsequent board feedback. Near zero speed the
report still has run=1, fault=0, Iq target=3 A, measured Iq=2.996 A, Id=-0.063 A,
VBUS=14.852 V and Uq=0.279 V. It indicates continued current control at the
configured torque-current ceiling, with no reported latched fault or voltage
saturation at that observation. Adding speed integral cannot demand more than
the existing 3 A ceiling. Actual load torque, motor KV and release behavior are
not yet known, so the data cannot establish the motor's physical torque limit
or rule out current/angle calibration errors. Higher-speed snapshots still
have substantial current ripple and are not an RMS measurement.

The new `load-response` host scenario exercises the actual initialized control
executor and reference publication at forward/reverse 200 and 700 rad/s. Its
fixture disables Ki only inside the host test to isolate proportional response.
At Kp=0.2, speed drops of 1, 10 and 15 rad/s request 0.2, 2 and 3 A; zero feedback
also requests the correctly signed 3 A and does not cause a stop. All existing
host scenarios pass (`host-load-response.log`). Scripted speed feedback does
not reproduce physical load, current tracking or supply dynamics and is not
proof of the board's stop cause.

The user edited the speed Ki to 0.09 during this investigation. No firmware
source, target, gains, current limits or board image were changed by the agent.
Only host diagnostics and captured observations were added. Keep the existing
drive telemetry for the pending motor/ripple and load investigations.
