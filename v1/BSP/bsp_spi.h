#ifndef BSP_SPI_H
#define BSP_SPI_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "gd32f30x.h"
#include "gd32f30x_spi.h"

/*
 * SPI0重映射引脚：
 *
 * PB3  -> SPI0_SCK
 * PB4  -> SPI0_MISO
 * PB5  -> SPI0_MOSI
 * PA15 -> 软件片选CS
 *
 * PB3、PB4、PA15默认属于JTAG，需要关闭JTAG并保留SWD。
 */
#define BSP_SPI_INSTANCE               SPI0

#define BSP_SPI_SCK_GPIO               GPIOB
#define BSP_SPI_SCK_PIN                GPIO_PIN_3

#define BSP_SPI_MISO_GPIO              GPIOB
#define BSP_SPI_MISO_PIN               GPIO_PIN_4

#define BSP_SPI_MOSI_GPIO              GPIOB
#define BSP_SPI_MOSI_PIN               GPIO_PIN_5

#define BSP_SPI_CS_GPIO                GPIOA
#define BSP_SPI_CS_PIN                 GPIO_PIN_15

/*
 * SPI0位于APB2：
 * APB2 = 120 MHz
 * SPI时钟 = 120 MHz / 16 = 7.5 MHz
 */
#define BSP_SPI_CLOCK_PRESCALER         SPI_PSC_16

/*
 * 默认轮询超时。
 *
 * 这里的Timeout是循环次数，不是毫秒。
 * BSP_SPI_WAIT_FOREVER表示永久等待。
 */
#define BSP_SPI_TIMEOUT_DEFAULT         1000000UL
#define BSP_SPI_WAIT_FOREVER            0xFFFFFFFFUL

/* 主机接收时发送的空闲数据 */
#define BSP_SPI_DUMMY_DATA              0xFFFFU

typedef enum
{
    BSP_SPI_OK = 0U,
    BSP_SPI_ERROR,
    BSP_SPI_BUSY,
    BSP_SPI_TIMEOUT
} BSP_SPI_StatusTypeDef;

typedef enum
{
    BSP_SPI_STATE_RESET = 0U,
    BSP_SPI_STATE_READY,
    BSP_SPI_STATE_BUSY_TX,
    BSP_SPI_STATE_BUSY_RX,
    BSP_SPI_STATE_BUSY_TX_RX,
    BSP_SPI_STATE_ERROR
} BSP_SPI_StateTypeDef;

/* 风格参考STM32 HAL的SPI_InitTypeDef */
typedef struct
{
    uint32_t Mode;
    uint32_t Direction;
    uint32_t DataSize;
    uint32_t ClockPolarityPhase;
    uint32_t NSS;
    uint32_t BaudRatePrescaler;
    uint32_t FirstBit;
} BSP_SPI_InitTypeDef;

/* 风格参考STM32 HAL的SPI_HandleTypeDef */
typedef struct
{
    uint32_t Instance;
    BSP_SPI_InitTypeDef Init;
    volatile BSP_SPI_StateTypeDef State;
} BSP_SPI_HandleTypeDef;

extern BSP_SPI_HandleTypeDef hspi0;

/* 初始化SPI0及其GPIO */
BSP_SPI_StatusTypeDef BSP_SPI_Init(
    BSP_SPI_HandleTypeDef *hspi);

/*
 * 软件片选控制。
 *
 * 通用SPI接口不会自动操作CS，因为有些器件的一次事务
 * 可能包含多次发送和接收。
 */
void BSP_SPI_CS_Select(void);
void BSP_SPI_CS_Deselect(void);

/*
 * 发送16位数据。
 *
 * Size单位是16位数据帧数量，不是字节数量。
 */
BSP_SPI_StatusTypeDef BSP_SPI_Transmit(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *Data,
    uint32_t Size,
    uint32_t Timeout);

/*
 * 接收16位数据。
 *
 * SPI主机接收时必须同时输出时钟，因此总线上会发送
 * BSP_SPI_DUMMY_DATA。
 */
BSP_SPI_StatusTypeDef BSP_SPI_Receive(
    BSP_SPI_HandleTypeDef *hspi,
    uint16_t *Data,
    uint32_t Size,
    uint32_t Timeout);

/* 全双工发送并接收16位数据 */
BSP_SPI_StatusTypeDef BSP_SPI_TransmitReceive(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *TxData,
    uint16_t *RxData,
    uint32_t Size,
    uint32_t Timeout);

/* 单个16位数据帧收发 */
BSP_SPI_StatusTypeDef BSP_SPI_TransmitReceive16(
    BSP_SPI_HandleTypeDef *hspi,
    uint16_t TxData,
    uint16_t *RxData,
    uint32_t Timeout);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SPI_H */
