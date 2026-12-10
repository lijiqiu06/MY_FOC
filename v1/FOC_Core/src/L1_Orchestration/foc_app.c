#include "L2_Core/foc_motor_aggregate.h"
#include "L1_Orchestration/foc_app.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

#include "L1_Orchestration/foc_system_types.h"
#include "L1_Orchestration/foc_output_mgr.h"
#include "L1_Orchestration/foc_indicator.h"
#include "L1_Orchestration/foc_init.h"
#include "L2_Core/Runtime/foc_queue.h"
#include "L2_Core/Runtime/foc_task_scheduler.h"
#include "L2_Core/Runtime/foc_debug_stream.h"
#include "L2_Core/Control/foc_ctrl_executor.h"
#include "L2_Core/Control/foc_ctrl_init.h"
#include "L2_Core/Control/foc_ctrl_sens_cogging_calib.h"
#include "L2_Core/Control/foc_ctrl_sens_reinit.h"
#include "L2_Core/Control/foc_ctrl_openloop.h"
#include "L2_Core/Control/foc_ctrl_source_mgr.h"
#include "L2_Core/Protocol/foc_protocol_handler.h"
#include "L2_Core/Protocol/foc_protocol_output.h"
#include "L3_Hal/foc_platform_api.h"
#include "L3_Hal/foc_math_transforms.h"
#include "L3_Hal/foc_sensor.h"
#include "LS_Config/foc_config.h"

static foc_system_t g_sys;
static foc_motor_t motor;

/* 主循环 fault 补发用本地缓存（不进 motor 状态） */
static uint8_t s_prev_system_fault = 0U;
static uint32_t s_speed_report_cycle;

#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_2ISR)
/* Temporary plateau diagnostic. Only the PWM ISR writes fast-current data.
 * Version its updates so main can pair measured dq current with applied voltage
 * without masking interrupts. No formatting or extra trigonometry in the ISR.
 */
static volatile uint32_t s_drive_diag_sequence;

static void FOC_App_ReportDriveLimit(void)
{
    const volatile foc_control_runtime_t *ctrl = &motor.ctrl;
    float iq, id;
    float iq_ref, ref, iq_limit, uq_cmd, uq_applied, ud_cmd, ud_applied, vbus, voltage_limit;
    uint32_t begin, end, cycles;
    unsigned int attempt;
    static char line[320];

    /* Outer-loop reference and VBUS are observations at the reporting instant;
     * only the fast-current/output group is versioned by this sequence.
     * Bound retries so telemetry cannot delay the service loop indefinitely.
     */
    for (attempt = 0U; attempt < 4U; attempt++)
    {
        begin = s_drive_diag_sequence;
        if ((begin & 1U) != 0U) continue;
        FOC_Platform_MemoryBarrier();
        iq = ctrl->iq_measured;
        id = ctrl->id_measured;
        uq_cmd = ctrl->uq;
        ud_cmd = ctrl->ud;
        uq_applied = motor.applied_output.uq;
        ud_applied = motor.applied_output.ud;
        cycles = motor.isr_timing.current_loop_cycles;
        FOC_Platform_MemoryBarrier();
        end = s_drive_diag_sequence;
        if ((begin == end) && ((end & 1U) == 0U)) break;
    }
    if ((attempt == 4U) || (motor.state.system_fault != 0U) ||
        (motor.state.current_loop_ready == 0U)) return;

    iq_ref = motor.ctrl_ref.iq_target;
    ref = motor.ctrl_ref.ramped_speed_rad_s;
    iq_limit = motor.speed_pid.out_max;
    vbus = motor.sensor.vbus.filtered;
    voltage_limit = fminf(ctrl->max_phase_voltage,
        motor.params.vbus_voltage * FOC_MATH_INV_SQRT3 *
        (2.0f * FOC_SVPWM_MAX_DUTY_CYCLE - 1.0f));
    snprintf(line, sizeof(line),
        "[DEBUG-speed-limit] ref_mrad_s=%ld iq_ref_mA=%ld iq_mA=%ld id_mA=%ld "
        "iq_limit_mA=%ld uq_cmd_mV=%ld uq_applied_mV=%ld dq_limit_mV=%ld "
        "ud_cmd_mV=%ld ud_applied_mV=%ld "
        "vbus_mV=%ld current_cycles=%lu\r\n",
        (long)(ref * 1000.0f), (long)(iq_ref * 1000.0f),
        (long)(iq * 1000.0f), (long)(id * 1000.0f), (long)(iq_limit * 1000.0f),
        (long)(uq_cmd * 1000.0f), (long)(uq_applied * 1000.0f),
        (long)(voltage_limit * 1000.0f), (long)(ud_cmd * 1000.0f),
        (long)(ud_applied * 1000.0f), (long)(vbus * 1000.0f),
        (unsigned long)cycles);
    FOC_Platform_WriteDebugText(line);
}
#endif

static void FOC_App_SchedTickBridge(void)
{
    ControlScheduler_RunTick(&g_sys.runtime.scheduler);
#if ((DEBUG_STREAM_ENABLE_SEMANTIC_REPORT == FOC_CFG_ENABLE) || \
     (DEBUG_STREAM_ENABLE_OSC_REPORT == FOC_CFG_ENABLE))
    DebugStream_SetExecutionCycles(&g_sys.runtime.monitor.stream,
        ControlScheduler_GetExecutionCycles(&g_sys.runtime.scheduler));
#endif
}

void FOC_App_Init(void)
{
    FOC_Platform_RuntimeInit();

    FOC_Platform_IndicatorInit();
    FOC_Platform_SetIndicator(FOC_LED_RUN_INDEX, 1U);
    FOC_Platform_SetIndicator(FOC_LED_COMM_INDEX, 1U);
    FOC_Platform_SetIndicator(FOC_LED_ERROR_INDEX, 1U);

    FOC_Init_Runtime(&g_sys, &motor,
                     FOC_App_SchedTickBridge,
                     FOC_App_ServiceTrigger,
                     FOC_App_ControlTrigger,
                     FOC_App_MonitorTrigger,
                     FOC_App_OnPwmUpdateISR,
#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_3ISR)
                     FOC_App_OnCurrentLoopISR
#else
                     0
#endif
                     );
    FOC_Init_MotorAndCalib(&motor);

    motor.state.control_phase = FOC_CONTROL_PHASE_NORMAL;
#if (FOC_CONTROL_LOW_SOURCE == FOC_CONTROL_SRC_OPENLOOP)
    FOC_OpenLoop_Init(&motor.openloop_state, &motor.params, &motor.cfg);
#endif

    {
        foc_source_mgr_ctx_t sm_ctx;

        FOC_ControlExecutor_BuildSourceMgrCtx(&motor, &motor.ctrl_ref, &sm_ctx);
        FOC_SourceMgr_Init(&sm_ctx,
                           (uint8_t)FOC_CONTROL_LOW_SOURCE,
                           (uint8_t)FOC_CONTROL_HIGH_SOURCE);
    }

    FOC_Init_Verify(&motor, &motor.sensor);
    FOC_OutputMgr_WriteStartupInfo(&motor);
    FOC_Indicator_Update(&motor, &g_sys.runtime);
}

void FOC_App_Start(void)
{
#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_3ISR)
    FOC_Platform_AuxTimerStart(FOC_AUX_TIMER_CURRENT_LOOP);
#endif
    FOC_Platform_StartControlTickSource();
    FOC_Platform_SetControlInterruptsEnabled(1U);
    s_speed_report_cycle = FOC_Platform_ReadCycleCounter();
}

/* 故障码 → 可读自然描述（主循环补发日志用） */
static const char *FOC_App_FaultDescription(uint8_t code)
{
    switch (code)
    {
    case FOC_FAULT_SENSOR_ADC_INVALID:     return "adc current sampling invalid";
    case FOC_FAULT_SENSOR_ENCODER_INVALID: return "encoder feedback invalid";
    case FOC_FAULT_UNDERVOLTAGE:           return "bus undervoltage";
    case FOC_FAULT_PROTOCOL_FRAME:         return "protocol frame error";
    case FOC_FAULT_PARAM_INVALID:          return "invalid parameter";
    case FOC_FAULT_INIT_FAILED:            return "initialization failed";
    case FOC_FAULT_ESTIMATOR_INVALID:      return "estimator invalid";
    default:                               return "unknown fault";
    }
}

/* fault 0→1 跃迁当轮，主循环补发完整详情（慢路径可靠输出） */
static void FOC_App_ReportFaultTransition(void)
{
    if ((motor.state.system_fault != 0U) && (s_prev_system_fault == 0U))
    {
        char line[COMMAND_MANAGER_REPLY_BUFFER_LEN];
        snprintf(line, sizeof(line), "fault: %s\r\n",
                 FOC_App_FaultDescription(motor.state.last_fault_code));
        FOC_Platform_WriteDebugText(line);
    }
    s_prev_system_fault = motor.state.system_fault;
}

/* Main-loop telemetry only: keep formatting and UART writes out of the ISRs.
 * The free-running counter subtraction also works across CYCCNT wraparound. */
static void FOC_App_ReportSpeed(void)
{
    uint32_t now = FOC_Platform_ReadCycleCounter();
    float speed_rad_s;
    uint8_t running;
    uint8_t fault_code;
    static char line[FOC_OUTPUT_FRAME_MAX_LEN];
    static char speed_text[24];
    static char rpm_text[24];

    if ((uint32_t)(now - s_speed_report_cycle) <
        FOC_PLATFORM_BASE_CLOCK_KHZ * 1000U)
    {
        return;
    }
    s_speed_report_cycle = now;
    running = motor.state.system_running;
    fault_code = motor.state.last_fault_code;

    /* A fault stops sensor updates. Do not label the cached pre-fault speed
     * as a current measurement while the motor may still be coasting. */
    if ((running == 0U) || (motor.state.system_fault != 0U) ||
        (motor.state.current_loop_ready == 0U) ||
        (motor.sensor.encoder_valid == 0U) ||
        (motor.sensor.mech_speed_valid == 0U))
    {
        snprintf(line, sizeof(line), "speed: unavailable, run=%u, fault=%u\r\n",
                 (unsigned int)running, (unsigned int)fault_code);
    }
    else
    {
        /* Mechanical encoder feedback in the same direction convention as
         * the speed controller; this is not the command or ramp reference. */
        speed_rad_s = (float)motor.params.direction * motor.sensor.mech_speed_rad_s;
        (void)Math_FormatFixed(speed_text, sizeof(speed_text), speed_rad_s, 2U);
        (void)Math_FormatFixed(rpm_text, sizeof(rpm_text),
                               speed_rad_s * (60.0f / FOC_MATH_TWO_PI), 1U);
        snprintf(line, sizeof(line), "speed: %s rad/s (%s rpm), run=%u, fault=%u\r\n",
                 speed_text, rpm_text, (unsigned int)running, (unsigned int)fault_code);
    }
    FOC_Platform_WriteDebugText(line);
#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_2ISR)
    if ((running != 0U) && (motor.state.system_fault == 0U) &&
        (motor.sensor.adc_valid != 0U) && (motor.sensor.encoder_valid != 0U))
    {
        FOC_App_ReportDriveLimit();
    }
#endif
}

void FOC_App_Loop(void)
{
    FOC_App_ReportFaultTransition();
    FOC_App_ReportSpeed();

    if (g_sys.runtime.tasks.monitor_pending != 0U)
    {
        g_sys.runtime.tasks.monitor_pending = 0U;

        if (g_sys.runtime.monitor.frame_active != 0U)
        {
            g_sys.runtime.tasks.monitor_pending = 1U;
            return;
        }

        FOC_OutputMgr_ProcessMonitorElements(&g_sys);
    }

    if (g_sys.runtime.tasks.service_pending != 0U)
    {
        uint8_t needs_param_dump   = 0U;
        uint8_t needs_config_dump  = 0U;
        uint8_t needs_state_dump   = 0U;
        uint8_t needs_system_info  = 0U;

        g_sys.runtime.tasks.service_pending = 0U;

        while (FIFO_Count(&g_sys.runtime.comm.rx_fifo) > 0U)
        {
            uint8_t frame[PROTOCOL_PARSER_RX_MAX_LEN];
            foc_protocol_frame_result_t result;

            (void)FIFO_Dequeue(&g_sys.runtime.comm.rx_fifo, frame);
            result = FOC_Protocol_ProcessSingle(&motor, frame, PROTOCOL_PARSER_RX_MAX_LEN);

            if (result.comm_active != 0U)
                g_sys.runtime.indicator.comm_pulse_counter = FOC_LED_COMM_PULSE_TICKS;

            if (result.needs_summary != 0U)
            {
                char summary_line[COMMAND_MANAGER_REPLY_BUFFER_LEN];
                FOC_Protocol_FormatSummaryLine(&motor, summary_line, sizeof(summary_line));
                (void)FIFO_Enqueue(&g_sys.runtime.output.tx_fifo, (uint8_t *)summary_line);
            }

            needs_param_dump   |= result.needs_param_dump;
            needs_config_dump  |= result.needs_config_dump;
            needs_state_dump   |= result.needs_state_dump;
            needs_system_info  |= result.needs_system_info;
        }

        if (needs_param_dump   != 0U) FOC_Protocol_QueueParams(&motor, &g_sys.runtime.output.tx_fifo);
        if (needs_config_dump  != 0U) FOC_Protocol_QueueConfigs(&motor, &g_sys.runtime.output.tx_fifo);
        if (needs_state_dump   != 0U) FOC_Protocol_QueueStates(&motor, &g_sys.runtime.output.tx_fifo);
        if (needs_system_info  != 0U) FOC_Protocol_QueueSystemInfo(&motor, &g_sys.runtime.output.tx_fifo);

#if (FOC_COGGING_CALIB_ENABLE == FOC_CFG_ENABLE)
        if (FOC_CoggingCalibIsDumpPending(&motor.cogging_calib_state) != 0U)
        {
            FOC_CoggingCalibClearDumpPending(&motor.cogging_calib_state);
            FOC_CoggingCalibDumpTable(&motor);
        }
        if (FOC_CoggingCalibIsExportPending(&motor.cogging_calib_state) != 0U)
        {
            FOC_CoggingCalibClearExportPending(&motor.cogging_calib_state);
            FOC_CoggingCalibExportTable(&motor);
        }
#endif
    }

    FOC_OutputMgr_FlushQueue(&g_sys);
}

void FOC_App_ServiceTrigger(void)
{
    
    FOC_OutputMgr_PollSources(&g_sys);
    g_sys.runtime.tasks.service_pending = 1U;
}

void FOC_App_MonitorTrigger(void)
{
#if ((DEBUG_STREAM_ENABLE_SEMANTIC_REPORT == FOC_CFG_ENABLE) || \
     (DEBUG_STREAM_ENABLE_OSC_REPORT == FOC_CFG_ENABLE))
    g_sys.runtime.monitor.frame_active = 1U;

    {
        monitor_element_t start_elem;
        start_elem.tag   = MONITOR_ELEM_FRAME_START;
        start_elem.aux   = 0U;
        start_elem.value = 0.0f;
        (void)FIFO_Enqueue(&g_sys.runtime.monitor.elem_fifo, (uint8_t *)&start_elem);
    }

    {
        monitor_element_t elem;
        while (DebugStream_PollNextValue(&g_sys.runtime.monitor.stream,
                                          &motor,
                                          FOC_Protocol_GetReportConfig(),
                                          &elem) != 0U)
        {
            (void)FIFO_Enqueue(&g_sys.runtime.monitor.elem_fifo, (uint8_t *)&elem);
        }
    }

    g_sys.runtime.monitor.frame_active = 0U;
    g_sys.runtime.tasks.monitor_pending = 1U;
#endif
}

#if (FOC_SPECIAL_PHASE_ABORT_ENABLE == FOC_CFG_ENABLE)
void FOC_App_AbortSpecialPhase(void)
{
    const char *aborted_phase = "UNKNOWN";

    switch (motor.state.control_phase)
    {
    case FOC_CONTROL_PHASE_COGGING_CALIB:
        aborted_phase = "COGGING_CALIB";
#if (FOC_COGGING_CALIB_ENABLE == FOC_CFG_ENABLE)
        FOC_CoggingCalib_Abort(&motor);
#endif
        break;
    case FOC_CONTROL_PHASE_REINIT:
        aborted_phase = "REINIT";
#if (FOC_REINIT_ENABLE == FOC_CFG_ENABLE)
        FOC_ReInit_Abort(&motor);
#endif
        break;
    default:
        break;
    }

    /* 突发通告（fast）：本函数可由 ISR(自动退出)或主循环(Y:A)调用，慢路径文本禁用于 ISR */
    {
        char msg[40];
        snprintf(msg, sizeof(msg), "abort:%s\r\n", aborted_phase);
        FOC_OutputMgr_WriteFastEvent(msg);
    }
    motor.state.control_phase = FOC_CONTROL_PHASE_NORMAL;
    motor.mode_transition.prev_control_mode_check = motor.state.control_mode;
    FOC_ControlExecutor_FullStop(&motor);
    FOC_Control_RebuildControlBasis(&motor);
}
#endif

void FOC_App_ControlTrigger(void)
{
    uint8_t phase;
    uint8_t cycle_result = FOC_CYCLE_OK;
    FOC_Indicator_Update(&motor, &g_sys.runtime);
    phase = motor.state.control_phase;
    if (motor.state.system_fault != 0U) return;

#if (FOC_SPECIAL_PHASE_ABORT_ENABLE == FOC_CFG_ENABLE)
    if (phase != FOC_CONTROL_PHASE_NORMAL)
    {
        if ((motor.state.motor_enabled == 0U) ||
            (motor.state.control_mode != motor.mode_transition.prev_control_mode_check))
        {
            FOC_App_AbortSpecialPhase();
            phase = FOC_CONTROL_PHASE_NORMAL;
        }
    }
#endif

#if (FOC_SENSOR_ENCODER_ENABLE == FOC_CFG_ENABLE) && (FOC_SENSOR_ANGLE_FAST_ENABLE == FOC_CFG_DISABLE)
    Sensor_ReadEncoder(&motor.sensor, FOC_CONTROL_DT_SEC);
#endif
    Sensor_ReadVBUS(&motor.sensor);


#if (FOC_ESTIMATOR_ENCODER_ENABLE == FOC_CFG_ENABLE)
    if ((motor.sensor.adc_valid == 0U) || (motor.sensor.encoder_valid == 0U))
#else
    if (motor.sensor.adc_valid == 0U)
#endif
    {
        motor.state.sensor_invalid_consecutive++;
        if (motor.state.control_skip_count < UINT32_MAX)
        {
            motor.state.control_skip_count++;
        }
        motor.state.last_fault_code = (motor.sensor.adc_valid == 0U) ?
            (uint8_t)FOC_FAULT_SENSOR_ADC_INVALID : (uint8_t)FOC_FAULT_SENSOR_ENCODER_INVALID;

        if (motor.state.sensor_invalid_consecutive >= FOC_DIAG_SENSOR_FAULT_THRESHOLD)
            FOC_ControlExecutor_OnCycleResult(&motor, (uint8_t)FOC_CYCLE_FAULT_SENSOR);
        return;
    }
    motor.state.sensor_invalid_consecutive = 0U;
    motor.state.last_fault_code = (uint8_t)FOC_FAULT_NONE;


#if (FOC_FEATURE_UNDERVOLTAGE_PROTECTION == FOC_CFG_ENABLE)
      if (motor.sensor.vbus.filtered < FOC_UNDERVOLTAGE_TRIP_VBUS_DEFAULT)
    {
        motor.state.last_fault_code = (uint8_t)FOC_FAULT_UNDERVOLTAGE;
        FOC_ControlExecutor_OnCycleResult(&motor, (uint8_t)FOC_CYCLE_FAULT_UVLO);
        return;
    }
#endif


    switch (phase)
    {
    case FOC_CONTROL_PHASE_NORMAL:
        if (motor.state.motor_enabled == 0U) return;
        cycle_result = FOC_ControlExecutor_RunCycle(&motor, FOC_CONTROL_DT_SEC);
        FOC_ControlExecutor_OnCycleResult(&motor, cycle_result);
        break;

    case FOC_CONTROL_PHASE_COGGING_CALIB:
#if (FOC_COGGING_CALIB_ENABLE == FOC_CFG_ENABLE)
        (void)FOC_CoggingCalib_RunStep(&motor, &motor.sensor, FOC_CONTROL_DT_SEC);
#endif
        break;

    case FOC_CONTROL_PHASE_REINIT:
#if (FOC_REINIT_ENABLE == FOC_CFG_ENABLE)
        (void)FOC_ReInit_RunStep(&motor, FOC_CONTROL_DT_SEC);
#endif
        break;

    default:
        break;
    }

    /* 控制过程末尾：单点发布控制参考，供电流环 ISR 原子获取 */
    FOC_ControlExecutor_PublishControlRef(&motor);
}

void FOC_App_OnPwmUpdateISR(void)
{
    if (motor.state.system_fault != 0U)
    {
        FOC_ControlExecutor_FullStop(&motor);
        return;
    }

    if (motor.state.system_running == 0U) return;

#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_3ISR)
    {
        uint32_t pwm_start = FOC_Platform_ReadCycleCounter();
        FOC_ControlExecutor_RunISR_PwmOnly(&motor);
        motor.isr_timing.pwm_isr_cycles = FOC_Platform_ReadCycleCounter() - pwm_start;
    }
#else
    s_drive_diag_sequence++;
    FOC_Platform_MemoryBarrier();
    FOC_ControlExecutor_RunISR(&motor);
    FOC_Platform_MemoryBarrier();
    s_drive_diag_sequence++;
#endif

#if (DEBUG_STREAM_ENABLE_OSC_REPORT == FOC_CFG_ENABLE) && (FOC_CURRENT_LOOP_ISR_MODE != FOC_ISR_MODE_3ISR)
    DebugStream_CaptureOscSnapshot(&g_sys.runtime.monitor.stream, &motor);
#endif
}

#if (FOC_CURRENT_LOOP_ISR_MODE == FOC_ISR_MODE_3ISR)
void FOC_App_OnCurrentLoopISR(void)
{
    if (motor.state.system_fault != 0U) return;
    if (motor.state.system_running == 0U) return;

    FOC_ControlExecutor_RunISR_CurrentLoop(&motor);

#if (DEBUG_STREAM_ENABLE_OSC_REPORT == FOC_CFG_ENABLE)
    DebugStream_CaptureOscSnapshot(&g_sys.runtime.monitor.stream, &motor);
#endif
}
#endif
