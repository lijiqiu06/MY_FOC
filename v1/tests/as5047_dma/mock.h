#ifndef AS5047_TEST_MOCK_H
#define AS5047_TEST_MOCK_H
#include <stdint.h>
#include <assert.h>
#define BSP_SPI_H
#define _2PI 6.283185307179586f
#define SPI0 0U
#define BSP_SPI_CS_GPIO 0U
#define BSP_SPI_CS_PIN 15U
#define BSP_SPI_TIMEOUT_DEFAULT 1000000UL
#define DMA0 0U
#define DMA_CH1 1U
#define DMA_FLAG_G 15U
#define DMA_INT_FTF 2U
#define DMA_INT_ERR 8U
#define DMA_INT_FLAG_FTF 2U
#define DMA_INT_FLAG_ERR 8U
#define DMA_PERIPHERAL_WIDTH_16BIT 1U
#define DMA_MEMORY_WIDTH_16BIT 1U
#define DMA_PERIPH_INCREASE_DISABLE 0U
#define DMA_MEMORY_INCREASE_DISABLE 0U
#define DMA_PERIPHERAL_TO_MEMORY 0U
#define DMA_PRIORITY_HIGH 2U
#define SPI_STAT_TRANS 128U
#define SPI_STAT_CONFERR 32U
#define SPI_STAT_RXORERR 64U
#define SPI_DMA_RECEIVE 1U
#define RCU_DMA0 0U
#define DMA0_Channel1_IRQn 12U
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define SET 1U
#define RESET 0U
typedef enum { BSP_SPI_OK, BSP_SPI_ERROR } BSP_SPI_StatusTypeDef;
typedef enum { BSP_SPI_STATE_RESET, BSP_SPI_STATE_READY,
               BSP_SPI_STATE_BUSY_TX_RX, BSP_SPI_STATE_ERROR } BSP_SPI_StateTypeDef;
typedef struct { uint32_t Instance; volatile BSP_SPI_StateTypeDef State; } BSP_SPI_HandleTypeDef;
static BSP_SPI_HandleTypeDef hspi0;
static uint32_t SystemCoreClock = 120000000U;
static uint32_t mock_ipsr, mock_mask, mock_dma_flags, mock_stat, mock_data;
static uint32_t mock_sync_calls, mock_rx_enabled, mock_cs = 1U;
static uint16_t mock_reply[8];
static uint16_t mock_sync_tx[8];
static unsigned int mock_reply_index;
typedef struct { uint32_t CTRL, CYCCNT; } mock_dwt_type;
static mock_dwt_type mock_dwt;
static mock_dwt_type *mock_clock(void) { mock_dwt.CYCCNT += 12U; return &mock_dwt; }
#define DWT mock_clock()
static struct { uint32_t DEMCR; } mock_core;
#define CoreDebug (&mock_core)
#define SPI_STAT(x) mock_stat
#define SPI_DATA(x) mock_data
static uint32_t __get_IPSR(void) { return mock_ipsr; }
static uint32_t __get_PRIMASK(void) { return mock_mask; }
static void __disable_irq(void) { mock_mask = 1U; }
static void __set_PRIMASK(uint32_t v) { mock_mask = v; }
static void __DMB(void) {}
static void gpio_bit_set(uint32_t p, uint32_t b) { (void)p; (void)b; mock_cs = 1U; }
static void gpio_bit_reset(uint32_t p, uint32_t b) { (void)p; (void)b; assert(mock_cs); mock_cs = 0U; }
typedef struct {
    uint32_t periph_addr, periph_width, memory_addr, memory_width;
    uint32_t periph_inc, memory_inc, direction, number, priority;
} dma_parameter_struct;
#define NOOP2(name) static void name(uint32_t a,uint32_t b) { (void)a; (void)b; }
#define NOOP1(name) static void name(uint32_t a) { (void)a; }
NOOP2(dma_channel_disable)
NOOP2(dma_channel_enable)
NOOP2(spi_dma_disable)
NOOP2(dma_circulation_disable)
NOOP2(dma_memory_to_memory_disable)
NOOP1(spi_disable)
NOOP1(rcu_periph_clock_enable)
NOOP1(NVIC_DisableIRQ)
NOOP1(NVIC_ClearPendingIRQ)
static void dma_flag_clear(uint32_t a,uint32_t b,uint32_t c) { (void)a; (void)b; mock_dma_flags &= ~c; }
static void dma_deinit(uint32_t a,uint32_t b) { (void)a; (void)b; mock_dma_flags = 0U; }
static uint32_t dma_interrupt_flag_get(uint32_t a,uint32_t b,uint32_t c) { (void)a; (void)b; return (mock_dma_flags & c) != 0U; }
static void spi_dma_enable(uint32_t a,uint32_t b) { (void)a; (void)b; mock_rx_enabled++; }
static void dma_transfer_number_config(uint32_t a,uint32_t b,uint32_t c) { (void)a; (void)b; assert(c == 1U); }
static void dma_struct_para_init(dma_parameter_struct *p) { *p = (dma_parameter_struct){0}; }
static void dma_init(uint32_t a,uint32_t b,dma_parameter_struct *p) { (void)a; (void)b; assert(p->number == 1U); }
static void dma_interrupt_enable(uint32_t a,uint32_t b,uint32_t c) { (void)a; (void)b; (void)c; }
static void nvic_irq_enable(uint32_t a,uint32_t b,uint32_t c) { (void)a; (void)b; (void)c; }
static BSP_SPI_StatusTypeDef BSP_SPI_Init(BSP_SPI_HandleTypeDef *h) { h->State = BSP_SPI_STATE_READY; return BSP_SPI_OK; }
static BSP_SPI_StatusTypeDef BSP_SPI_TransmitReceive16(BSP_SPI_HandleTypeDef *h,uint16_t tx,uint16_t *rx,uint32_t t)
{
    (void)h; (void)tx; (void)t;
    mock_sync_calls++;
    assert(mock_reply_index < 8U);
    mock_sync_tx[mock_reply_index] = tx;
    *rx = mock_reply[mock_reply_index++];
    return BSP_SPI_OK;
}
#endif
