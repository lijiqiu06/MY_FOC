#include "L3_Hal/foc_platform_api.h"
#include "LS_Config/foc_config.h"

#include <string.h>

#include "gd32f30x.h"
#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "bsp_tim.h"
#include "bsp_uart.h"
#include "systick.h"
#include "AS5047P.h"

#define FOC_PLATFORM_CURRENT_MIDPOINT_RAW 2048.0f
#define FOC_PLATFORM_CURRENT_A_PER_COUNT 0.0134310134f
#define FOC_PLATFORM_VREF_MV 3300UL
#define FOC_PLATFORM_VBUS_RTOP_OHM 200000UL
#define FOC_PLATFORM_VBUS_RBOTTOM_OHM 15000UL
#define FOC_PLATFORM_FAST_TX_CAPACITY 96U

static FOC_Platform_IsrCallback_t s_pwm_callback;
static FOC_Platform_IsrCallback_t s_tick_callback;
static volatile uint8_t s_control_callbacks_enabled;
static uint8_t s_fast_tx_buffer[FOC_PLATFORM_FAST_TX_CAPACITY];
static uint8_t s_uart_rx_byte;
static uint8_t s_uart_rx_accumulator[PROTOCOL_PARSER_RX_MAX_LEN];
static volatile uint16_t s_uart_rx_accumulator_length;
static uint8_t s_uart_rx_frame[PROTOCOL_PARSER_RX_MAX_LEN];
static volatile uint16_t s_uart_rx_frame_length;
static float s_vbus_latest;
static uint8_t s_vbus_valid;

static BSP_GPIO_HandleTypeDef s_run_led =
    BSP_GPIO_OUTPUT_PP_INIT(
        GPIOC,
        GPIO_PIN_13,
        BSP_GPIO_LOW,
        BSP_GPIO_ACTIVE_HIGH);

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

static void FOC_Platform_StartFastWrite(const uint8_t *data, uint16_t length)
{
    if ((data == 0) || (length == 0U) ||
        (BSP_UART_GetTxState(&huart1) != BSP_UART_STATE_READY))
    {
        return;
    }

    if (length > FOC_PLATFORM_FAST_TX_CAPACITY)
    {
        length = FOC_PLATFORM_FAST_TX_CAPACITY;
    }

    memcpy(s_fast_tx_buffer, data, length);
    (void)BSP_UART_Transmit_DMA(&huart1,
                                s_fast_tx_buffer,
                                (uint32_t)length);
}

void FOC_Platform_RuntimeInit(void)
{
    systick_config();
    nvic_priority_group_set(NVIC_PRIGROUP_PRE4_SUB0);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void FOC_Platform_SetPwmUpdateCallback(FOC_Platform_IsrCallback_t callback)
{
    s_pwm_callback = callback;
}

void FOC_Platform_ControlTickSourceInit(void)
{
    (void)BSP_TIM_Base_Init(&htim5);
}

void FOC_Platform_SetControlTickCallback(FOC_Platform_IsrCallback_t callback)
{
    s_tick_callback = callback;
}

void FOC_Platform_StartControlTickSource(void)
{
    (void)BSP_TIM_Base_Start_IT(&htim5);
}

void FOC_Platform_SetControlInterruptsEnabled(uint8_t enable)
{
    if (enable != 0U)
    {
        /* Startup diagnostics are sent with a blocking UART write after the
         * calibration. That pause is longer than the AS5047P cache timeout.
         * Refresh synchronously in main context before the first 20 kHz ISR;
         * otherwise its first read invalidates the stale cache and the core
         * immediately latches an encoder fault. */
        (void)AS5047_GetAngleF(0);
        __DMB();
        s_control_callbacks_enabled = 1U;
    }
    else
    {
        s_control_callbacks_enabled = 0U;
    }
}

void FOC_Platform_AuxTimerInit(FOC_Platform_AuxTimerId_t id,
                               uint32_t freq_hz,
                               FOC_Platform_IsrCallback_t callback)
{
    (void)id;
    (void)freq_hz;
    (void)callback;
}

void FOC_Platform_AuxTimerStart(FOC_Platform_AuxTimerId_t id)
{
    (void)id;
}

void FOC_Platform_AuxTimerStop(FOC_Platform_AuxTimerId_t id)
{
    (void)id;
}

void FOC_Platform_SetAuxTimerCallback(FOC_Platform_AuxTimerId_t id,
                                      FOC_Platform_IsrCallback_t callback)
{
    (void)id;
    (void)callback;
}

void FOC_Platform_WaitMs(uint32_t ms)
{
    delay_1ms(ms);
}

void FOC_Platform_MemoryBarrier(void)
{
    __DMB();
}

void FOC_Platform_IndicatorInit(void)
{
    (void)BSP_GPIO_Init(&s_run_led);
}

void FOC_Platform_SetIndicator(uint8_t led_index, uint8_t on)
{
    if (led_index == FOC_LED_RUN_INDEX)
    {
        (void)BSP_GPIO_WritePin(&s_run_led,
                                (on != 0U) ? BSP_GPIO_HIGH : BSP_GPIO_LOW);
    }
}

void FOC_Platform_CommInit(void)
{
    (void)BSP_UART_Init(&huart1);
    s_uart_rx_accumulator_length = 0U;
    s_uart_rx_frame_length = 0U;
    (void)BSP_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}

uint16_t FOC_Platform_CommSource_ReadFrame(FOC_Platform_CommSourceId_t id,
                                           uint8_t *buffer,
                                           uint16_t max_len)
{
    uint16_t length;

    if ((id != FOC_COMM_SOURCE_0) || (buffer == 0) || (max_len == 0U))
    {
        return 0U;
    }

    /* USART2 has a higher IRQ priority than the 1 ms scheduler. Protect the
     * completed-frame handoff while the scheduler copies it into the core. */
    NVIC_DisableIRQ(BSP_UART_IRQn);
    length = s_uart_rx_frame_length;
    if ((length == 0U) || (length > max_len))
    {
        if (length > max_len)
        {
            s_uart_rx_frame_length = 0U;
        }
        NVIC_EnableIRQ(BSP_UART_IRQn);
        return 0U;
    }

    memset(buffer, 0, max_len);
    memcpy(buffer, s_uart_rx_frame, length);
    __DMB();
    s_uart_rx_frame_length = 0U;
    NVIC_EnableIRQ(BSP_UART_IRQn);
    return length;
}

void FOC_Platform_WriteDebugText(const char *str)
{
    uint32_t length;

    if (str == 0)
    {
        return;
    }

    length = (uint32_t)strlen(str);
    (void)BSP_UART_Transmit(&huart1,
                            (const uint8_t *)str,
                            length,
                            BSP_UART_TIMEOUT_DEFAULT);
}

void FOC_Platform_WriteDebugFast(const char *str)
{
    uint16_t length;

    if (str == 0)
    {
        return;
    }

    length = 0U;
    while ((length < FOC_PLATFORM_FAST_TX_CAPACITY) &&
           (str[length] != '\0'))
    {
        length++;
    }
    FOC_Platform_StartFastWrite((const uint8_t *)str, length);
}

void FOC_Platform_WriteStatusByte(uint8_t status_code)
{
    FOC_Platform_StartFastWrite(&status_code, 1U);
}

void FOC_Platform_SensorInputInit(void)
{
    /* TIMER0 is the ADC trigger source. Run its counter with the main output
     * gate still disabled so zero-current calibration receives samples. */
    if (htim0.State == BSP_TIM_STATE_RESET)
    {
        (void)BSP_TIM_PWM_Init(&htim0);
    }
    (void)BSP_TIM_PWM_SetDuty3(&htim0, 500U, 500U, 500U);
    timer_enable(htim0.Instance);

    AS5047_Init();
    (void)BSP_ADC_Init();
    (void)BSP_ADC_VBusStart();
}

void FOC_Platform_SetSensorSampleOffsetPercent(float percent)
{
    /* TIMER0 CH3 PWM1 fixes the TRGO rising edge near the counter peak.
     * BSP_TIM_ADC_TRIGGER_PERMILLE owns this board's low-side sampling phase;
     * the generic core offset does not move the hardware trigger. */
    (void)percent;
}

uint8_t FOC_Platform_ReadPhaseCurrent(float *phase_current_a,
                                      float *phase_current_b,
                                      float *phase_current_c)
{
    BSP_ADC_CurrentRawTypeDef raw;

    (void)phase_current_c;
    if ((phase_current_a == 0) || (phase_current_b == 0) ||
        (BSP_ADC_CurrentGetLatest(&raw) == 0UL))
    {
        return 0U;
    }

    *phase_current_a = ((float)raw.IU - FOC_PLATFORM_CURRENT_MIDPOINT_RAW) *
                       FOC_PLATFORM_CURRENT_A_PER_COUNT;
    *phase_current_b = ((float)raw.IV - FOC_PLATFORM_CURRENT_MIDPOINT_RAW) *
                       FOC_PLATFORM_CURRENT_A_PER_COUNT;
    return 1U;
}

uint8_t FOC_Platform_ReadMechanicalAngleRad(float *angle_rad)
{
    float angle;

    if (angle_rad == 0)
    {
        return 0U;
    }

    angle = AS5047_GetAngleF(0);
    if (AS5047_AngleValid == 0U)
    {
        return 0U;
    }

    if (angle >= 6.28318530717958647692f)
    {
        angle = 0.0f;
    }
    *angle_rad = angle;
    return 1U;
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
        (void)BSP_ADC_VBusStart();
    }
    else if (status == BSP_ADC_NOT_READY)
    {
        (void)BSP_ADC_VBusStart();
    }

    if (s_vbus_valid == 0U)
    {
        return 0U;
    }

    *vbus_v = s_vbus_latest;
    return 1U;
}

void FOC_Platform_PWMInit(void)
{
    if ((htim0.State == BSP_TIM_STATE_RESET) ||
        (htim0.State == BSP_TIM_STATE_ERROR))
    {
        (void)BSP_TIM_PWM_Init(&htim0);
    }
}

void FOC_Platform_PWMStart(void)
{
    if (htim0.State == BSP_TIM_STATE_READY)
    {
        (void)BSP_TIM_PWM_Start(&htim0);
    }
}

void FOC_Platform_PWMSetDutyCycleTripleFloat(float duty_a,
                                             float duty_b,
                                             float duty_c)
{
    uint16_t duty_a_permille = FOC_Platform_DutyToPermille(duty_a);
    uint16_t duty_b_permille = FOC_Platform_DutyToPermille(duty_b);
    uint16_t duty_c_permille = FOC_Platform_DutyToPermille(duty_c);

    /* Power-stage wiring: physical A/B/C -> TIMER0 CH2/CH1/CH0. */
    (void)BSP_TIM_PWM_SetDuty3(&htim0,
                               duty_c_permille,
                               duty_b_permille,
                               duty_a_permille);
}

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

void BSP_ADC_CurrentConvCpltCallback(void)
{
    if ((s_control_callbacks_enabled != 0U) &&
        (s_pwm_callback != 0))
    {
        s_pwm_callback();
    }
}

void BSP_TIM_PeriodElapsedCallback(BSP_TIM_HandleTypeDef *htim)
{
    if ((htim == &htim5) &&
        (s_control_callbacks_enabled != 0U) &&
        (s_tick_callback != 0))
    {
        s_tick_callback();
    }
}

void BSP_UART_RxCpltCallback(BSP_UART_HandleTypeDef *huart)
{
    uint8_t byte;
    uint16_t length;

    if (huart != &huart1)
    {
        return;
    }

    byte = s_uart_rx_byte;
    length = s_uart_rx_accumulator_length;

    /*
     * length == 1时，当前字节是设备地址。
     * 本机地址也是'a'，不能把第二个'a'误判成新帧头。
     */
    if ((byte == (uint8_t)FOC_PROTOCOL_FRAME_HEAD_CHAR) &&
        (length != 1U))
    {
        s_uart_rx_accumulator[0] = byte;
        length = 1U;
    }
    else if (length != 0U)
    {
        if (length < PROTOCOL_PARSER_RX_MAX_LEN)
        {
            s_uart_rx_accumulator[length] = byte;
            length++;
        }
        else
        {
            length = 0U;
        }

        if (byte == (uint8_t)FOC_PROTOCOL_FRAME_TAIL_CHAR)
        {
            if ((length >= PROTOCOL_PARSER_MIN_FRAME_LEN) &&
                (s_uart_rx_frame_length == 0U))
            {
                memcpy(s_uart_rx_frame,
                       s_uart_rx_accumulator,
                       length);
                __DMB();
                s_uart_rx_frame_length = length;
            }
            length = 0U;
        }
    }

    s_uart_rx_accumulator_length = length;
    (void)BSP_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}

void BSP_UART_ErrorCallback(BSP_UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
    {
        return;
    }

    s_uart_rx_accumulator_length = 0U;
    (void)BSP_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
}
