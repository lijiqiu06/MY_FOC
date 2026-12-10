#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "gd32f30x.h"
#include "gd32f30x_usart.h"

/*
 * GD32标准库命名：
 *
 * PB10 -> USART2_TX
 * PB11 -> USART2_RX
 *
 * 该USART2对应STM32命名习惯中的USART3。
 */
#define BSP_UART_INSTANCE                   USART2

#define BSP_UART_TX_GPIO_PORT               GPIOB
#define BSP_UART_TX_GPIO_PIN                GPIO_PIN_10

#define BSP_UART_RX_GPIO_PORT               GPIOB
#define BSP_UART_RX_GPIO_PIN                GPIO_PIN_11

#define BSP_UART_BAUDRATE                   115200UL

/*
 * USART2_TX的硬件DMA请求固定映射到DMA0 Channel1，
 * 与AS5047P的SPI0_RX DMA冲突。
 *
 * 为保持现有BSP_UART_Transmit_DMA()调用方式不变，
 * 底层改用USART TBE/TC中断完成非阻塞发送。
 */
#define BSP_UART_IRQn                       USART2_IRQn

/*
 * ADC电流环中断使用优先级0。
 * UART使用优先级1，避免影响FOC控制。
 */
#define BSP_UART_IRQ_PREEMPT_PRIORITY       1U
#define BSP_UART_IRQ_SUB_PRIORITY           0U

/*
 * 保留旧接口的单次最大长度限制。
 */
#define BSP_UART_DMA_MAX_TRANSFER           65535UL

/*
 * 阻塞接口的Timeout单位是轮询次数，不是毫秒。
 */
#define BSP_UART_TIMEOUT_DEFAULT            1000000UL
#define BSP_UART_WAIT_FOREVER               0xFFFFFFFFUL

/*
 * 是否将printf重定向到阻塞UART发送。
 */
#ifndef BSP_UART_ENABLE_PRINTF_RETARGET
#define BSP_UART_ENABLE_PRINTF_RETARGET     1U
#endif

/* UART工作模式 */
#define BSP_UART_MODE_RX                    0x00000001UL
#define BSP_UART_MODE_TX                    0x00000002UL
#define BSP_UART_MODE_TX_RX                 \
    (BSP_UART_MODE_RX | BSP_UART_MODE_TX)

/* 当前板上没有RTS、CTS引脚 */
#define BSP_UART_HWCONTROL_NONE             0x00000000UL

/* 错误码 */
#define BSP_UART_ERROR_NONE                 0x00000000UL
#define BSP_UART_ERROR_PARITY               0x00000001UL
#define BSP_UART_ERROR_NOISE                0x00000002UL
#define BSP_UART_ERROR_FRAME                0x00000004UL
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

/*
 * 风格参考STM32 HAL的UART_InitTypeDef。
 */
typedef struct
{
    uint32_t BaudRate;
    uint32_t WordLength;
    uint32_t StopBits;
    uint32_t Parity;
    uint32_t Mode;
    uint32_t HardwareFlowControl;
} BSP_UART_InitTypeDef;

/*
 * 风格参考STM32 HAL的UART_HandleTypeDef。
 */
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

extern BSP_UART_HandleTypeDef huart1;

/* 初始化USART2和PB10/PB11 */
BSP_UART_StatusTypeDef BSP_UART_Init(
    BSP_UART_HandleTypeDef *huart);

/*
 * 阻塞发送。
 *
 * 适合：
 *   启动信息
 *   故障信息
 *   少量调试输出
 */
BSP_UART_StatusTypeDef BSP_UART_Transmit(
    BSP_UART_HandleTypeDef *huart,
    const uint8_t *Data,
    uint32_t Size,
    uint32_t Timeout);

/*
 * 兼容旧接口的非阻塞发送。
 *
 * USART2_TX与AS5047P的SPI0_RX共用DMA0 Channel1，
 * 因此内部使用TBE/TC中断，不使用硬件DMA。
 * 函数返回BSP_UART_OK只表示非阻塞发送已经启动。
 * 真正发送完成后调用BSP_UART_TxCpltCallback()。
 *
 * Data指向的缓冲区在回调发生前必须保持有效，
 * 并且不能被修改。
 */
BSP_UART_StatusTypeDef BSP_UART_Transmit_DMA(
    BSP_UART_HandleTypeDef *huart,
    const uint8_t *Data,
    uint32_t Size);

/* 终止由BSP_UART_Transmit_DMA()启动的非阻塞发送 */
BSP_UART_StatusTypeDef BSP_UART_AbortTransmit_DMA(
    BSP_UART_HandleTypeDef *huart);

/* 阻塞接收 */
BSP_UART_StatusTypeDef BSP_UART_Receive(
    BSP_UART_HandleTypeDef *huart,
    uint8_t *Data,
    uint32_t Size,
    uint32_t Timeout);

/* 中断接收指定长度的数据 */
BSP_UART_StatusTypeDef BSP_UART_Receive_IT(
    BSP_UART_HandleTypeDef *huart,
    uint8_t *Data,
    uint32_t Size);

/* 终止中断接收 */
BSP_UART_StatusTypeDef BSP_UART_AbortReceive_IT(
    BSP_UART_HandleTypeDef *huart);

/* USART2中断内部处理函数 */
void BSP_UART_IRQHandler(
    BSP_UART_HandleTypeDef *huart);

/* 保留的旧兼容入口；USART2配置下不再使用 */
void BSP_UART_DMA_IRQHandler(
    BSP_UART_HandleTypeDef *huart);

/* 获取状态 */
BSP_UART_StateTypeDef BSP_UART_GetTxState(
    const BSP_UART_HandleTypeDef *huart);

BSP_UART_StateTypeDef BSP_UART_GetRxState(
    const BSP_UART_HandleTypeDef *huart);

uint32_t BSP_UART_GetError(
    const BSP_UART_HandleTypeDef *huart);

/*
 * 弱回调函数，可在其他.c文件中重新实现。
 *
 * TxCplt回调发生时，UART最后一个停止位已经发送完毕。
 */
void BSP_UART_TxCpltCallback(
    BSP_UART_HandleTypeDef *huart);

void BSP_UART_RxCpltCallback(
    BSP_UART_HandleTypeDef *huart);

void BSP_UART_ErrorCallback(
    BSP_UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
