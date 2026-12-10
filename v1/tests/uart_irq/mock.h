#ifndef UART_IRQ_TEST_MOCK_H
#define UART_IRQ_TEST_MOCK_H

#include <assert.h>
#include <stdint.h>

/* Skip the target BSP header; this host test supplies the required surface. */
#define BSP_UART_H

#define USART2                              2UL
#define GPIOB                              1UL
#define GPIO_PIN_10                        (1UL << 10)
#define GPIO_PIN_11                        (1UL << 11)
#define RCU_GPIOB                          (1UL << 0)
#define RCU_USART2                         (1UL << 1)
#define USART2_IRQn                        39UL

#define BSP_UART_INSTANCE                  USART2
#define BSP_UART_TX_GPIO_PORT              GPIOB
#define BSP_UART_TX_GPIO_PIN               GPIO_PIN_10
#define BSP_UART_RX_GPIO_PORT              GPIOB
#define BSP_UART_RX_GPIO_PIN               GPIO_PIN_11
#define BSP_UART_BAUDRATE                  115200UL
#define BSP_UART_IRQn                      USART2_IRQn
#define BSP_UART_IRQ_PREEMPT_PRIORITY      1U
#define BSP_UART_IRQ_SUB_PRIORITY          0U
#define BSP_UART_DMA_MAX_TRANSFER          65535UL
#define BSP_UART_TIMEOUT_DEFAULT           1000000UL
#define BSP_UART_WAIT_FOREVER              0xFFFFFFFFUL
#define BSP_UART_ENABLE_PRINTF_RETARGET    0U

#define BSP_UART_MODE_RX                   0x00000001UL
#define BSP_UART_MODE_TX                   0x00000002UL
#define BSP_UART_MODE_TX_RX                (BSP_UART_MODE_RX | BSP_UART_MODE_TX)
#define BSP_UART_HWCONTROL_NONE            0x00000000UL

#define BSP_UART_ERROR_NONE                0x00000000UL
#define BSP_UART_ERROR_PARITY              0x00000001UL
#define BSP_UART_ERROR_NOISE               0x00000002UL
#define BSP_UART_ERROR_FRAME               0x00000004UL
#define BSP_UART_ERROR_OVERRUN              0x00000008UL
#define BSP_UART_ERROR_DMA                  0x00000010UL

typedef enum
{
    BSP_UART_OK = 0U,
    BSP_UART_ERROR,
    BSP_UART_BUSY,
    BSP_UART_TIMEOUT
} BSP_UART_StatusTypeDef;

typedef enum
{
    BSP_UART_STATE_RESET = 0U,
    BSP_UART_STATE_READY,
    BSP_UART_STATE_BUSY_TX,
    BSP_UART_STATE_BUSY_TX_DMA,
    BSP_UART_STATE_BUSY_RX,
    BSP_UART_STATE_ERROR
} BSP_UART_StateTypeDef;

typedef struct
{
    uint32_t BaudRate;
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
    uint32_t HardwareFlowControl;
} BSP_UART_InitTypeDef;

typedef struct
{
    uint32_t Instance;
    BSP_UART_InitTypeDef Init;
    const uint8_t *pTxBuffPtr;
    uint32_t TxXferSize;
    volatile uint32_t TxXferCount;
    uint8_t *pRxBuffPtr;
    uint32_t RxXferSize;
    volatile uint32_t RxXferCount;
    volatile BSP_UART_StateTypeDef gState;
    volatile BSP_UART_StateTypeDef RxState;
    volatile uint32_t ErrorCode;
} BSP_UART_HandleTypeDef;

void BSP_UART_TxCpltCallback(BSP_UART_HandleTypeDef *huart);
void BSP_UART_RxCpltCallback(BSP_UART_HandleTypeDef *huart);
void BSP_UART_ErrorCallback(BSP_UART_HandleTypeDef *huart);

#define USART_WL_8BIT                      8UL
#define USART_STB_1BIT                     1UL
#define USART_STB_2BIT                     2UL
#define USART_PM_NONE                      0UL
#define USART_PM_EVEN                      2UL
#define USART_PM_ODD                       3UL
#define USART_RTS_DISABLE                  0UL
#define USART_CTS_DISABLE                  0UL
#define USART_RECEIVE_ENABLE               1UL
#define USART_RECEIVE_DISABLE              0UL
#define USART_TRANSMIT_ENABLE              1UL
#define USART_TRANSMIT_DISABLE             0UL
#define USART_TRANSMIT_DMA_ENABLE          1UL
#define USART_TRANSMIT_DMA_DISABLE         0UL

#define USART_FLAG_PERR                    (1UL << 0)
#define USART_FLAG_NERR                    (1UL << 1)
#define USART_FLAG_FERR                    (1UL << 2)
#define USART_FLAG_ORERR                   (1UL << 3)
#define USART_FLAG_RBNE                    (1UL << 4)
#define USART_FLAG_TBE                     (1UL << 5)
#define USART_FLAG_TC                      (1UL << 6)

#define USART_INT_PERR                     USART_FLAG_PERR
#define USART_INT_ERR                      (1UL << 7)
#define USART_INT_RBNE                     USART_FLAG_RBNE
#define USART_INT_TBE                      USART_FLAG_TBE
#define USART_INT_TC                       USART_FLAG_TC

#define USART_INT_FLAG_RBNE                USART_FLAG_RBNE
#define USART_INT_FLAG_TBE                 USART_FLAG_TBE
#define USART_INT_FLAG_TC                  USART_FLAG_TC

#define GPIO_MODE_AF_PP                    1UL
#define GPIO_MODE_IN_FLOATING              2UL
#define GPIO_OSPEED_50MHZ                  50UL
#define SET                                 1U
#define RESET                               0U

typedef uint32_t usart_flag_enum;
typedef uint32_t FlagStatus;

static uint32_t mock_clock_mask;
static uint32_t mock_irq_enabled;
static uint32_t mock_interrupt_enable;
static uint32_t mock_flags;
static uint32_t mock_dma_tx_enable_count;
static uint8_t mock_rx_data;
static uint8_t mock_tx_data[32];
static uint32_t mock_tx_length;
static volatile uint32_t mock_stat0;
static volatile uint32_t mock_data_reg;

#define USART_STAT0(instance)              mock_stat0
#define USART_DATA(instance)               mock_data_reg

static void __DMB(void) {}

static void rcu_periph_clock_enable(uint32_t peripheral)
{
    mock_clock_mask |= peripheral;
}

static void gpio_init(uint32_t port,
                      uint32_t mode,
                      uint32_t speed,
                      uint32_t pins)
{
    assert(port == GPIOB);
    assert((mode == GPIO_MODE_AF_PP) || (mode == GPIO_MODE_IN_FLOATING));
    assert(speed == GPIO_OSPEED_50MHZ);
    assert((pins == GPIO_PIN_10) || (pins == GPIO_PIN_11));
}

static void nvic_irq_enable(uint32_t irq, uint32_t preempt, uint32_t sub)
{
    assert(irq == USART2_IRQn);
    assert(preempt == BSP_UART_IRQ_PREEMPT_PRIORITY);
    assert(sub == BSP_UART_IRQ_SUB_PRIORITY);
    mock_irq_enabled = 1U;
}

static void usart_disable(uint32_t instance) { assert(instance == USART2); }
static void usart_enable(uint32_t instance) { assert(instance == USART2); }
static void usart_deinit(uint32_t instance) { assert(instance == USART2); }
static void usart_baudrate_set(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == BSP_UART_BAUDRATE); }
static void usart_word_length_set(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_WL_8BIT); }
static void usart_stop_bit_set(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_STB_1BIT); }
static void usart_parity_config(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_PM_NONE); }
static void usart_hardware_flow_rts_config(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_RTS_DISABLE); }
static void usart_hardware_flow_cts_config(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_CTS_DISABLE); }
static void usart_receive_config(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_RECEIVE_ENABLE); }
static void usart_transmit_config(uint32_t instance, uint32_t value)
{ assert(instance == USART2); assert(value == USART_TRANSMIT_ENABLE); }

static void usart_dma_transmit_config(uint32_t instance, uint32_t value)
{
    assert(instance == USART2);
    if (value == USART_TRANSMIT_DMA_ENABLE)
    {
        mock_dma_tx_enable_count++;
    }
}

static void usart_interrupt_enable(uint32_t instance, uint32_t interrupt)
{
    assert(instance == USART2);
    mock_interrupt_enable |= interrupt;
}

static void usart_interrupt_disable(uint32_t instance, uint32_t interrupt)
{
    assert(instance == USART2);
    mock_interrupt_enable &= ~interrupt;
}

static FlagStatus usart_flag_get(uint32_t instance, usart_flag_enum flag)
{
    assert(instance == USART2);
    return ((mock_flags & flag) != 0U) ? SET : RESET;
}

static void usart_flag_clear(uint32_t instance, usart_flag_enum flag)
{
    assert(instance == USART2);
    mock_flags &= ~flag;
}

static FlagStatus usart_interrupt_flag_get(uint32_t instance, uint32_t flag)
{
    assert(instance == USART2);
    return (((mock_interrupt_enable & flag) != 0U) &&
            ((mock_flags & flag) != 0U)) ? SET : RESET;
}

static void usart_interrupt_flag_clear(uint32_t instance, uint32_t flag)
{
    assert(instance == USART2);
    mock_flags &= ~flag;
}

static void usart_data_transmit(uint32_t instance, uint16_t data)
{
    assert(instance == USART2);
    assert(mock_tx_length < sizeof(mock_tx_data));
    mock_tx_data[mock_tx_length++] = (uint8_t)data;
    mock_flags &= ~USART_FLAG_TC;
}

static uint16_t usart_data_receive(uint32_t instance)
{
    assert(instance == USART2);
    mock_flags &= ~USART_FLAG_RBNE;
    return mock_rx_data;
}

#endif /* UART_IRQ_TEST_MOCK_H */
