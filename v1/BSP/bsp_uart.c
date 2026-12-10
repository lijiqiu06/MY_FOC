#include "bsp_uart.h"

#include <stdio.h>

#include "gd32f30x_gpio.h"
#include "gd32f30x_misc.h"
#include "gd32f30x_rcu.h"

/*
 * PB10/PB11：
 * 115200、8位、1停止位、无校验、无流控。
 */
BSP_UART_HandleTypeDef huart1 =
{
    BSP_UART_INSTANCE,

    {
        BSP_UART_BAUDRATE,
        USART_WL_8BIT,
        USART_STB_1BIT,
        USART_PM_NONE,
        BSP_UART_MODE_TX_RX,
        BSP_UART_HWCONTROL_NONE
    },

    0,
    0UL,
    0UL,

    0,
    0UL,
    0UL,

    BSP_UART_STATE_RESET,
    BSP_UART_STATE_RESET,

    BSP_UART_ERROR_NONE
};

static uint8_t BSP_UART_IsValidHandle(
    const BSP_UART_HandleTypeDef *huart);

static uint8_t BSP_UART_IsValidInit(
    const BSP_UART_HandleTypeDef *huart);

static void BSP_UART_MspInit(
    BSP_UART_HandleTypeDef *huart);

static BSP_UART_StatusTypeDef BSP_UART_WaitFlag(
    BSP_UART_HandleTypeDef *huart,
    usart_flag_enum Flag,
    FlagStatus ExpectedState,
    uint32_t Timeout);

static uint32_t BSP_UART_ReadReceiveError(
    BSP_UART_HandleTypeDef *huart);

static void BSP_UART_ClearReceiveError(
    BSP_UART_HandleTypeDef *huart);


/*
 * 检查UART句柄。
 */
static uint8_t BSP_UART_IsValidHandle(
    const BSP_UART_HandleTypeDef *huart)
{
    if (huart == 0)
    {
        return 0U;
    }

    if (huart->Instance != BSP_UART_INSTANCE)
    {
        return 0U;
    }

    return 1U;
}


/*
 * 检查初始化参数。
 */
static uint8_t BSP_UART_IsValidInit(
    const BSP_UART_HandleTypeDef *huart)
{
    uint32_t mode;

    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return 0U;
    }

    if (huart->Init.BaudRate == 0UL)
    {
        return 0U;
    }

    /*
     * 当前发送和接收接口以uint8_t为单位。
     */
    if (huart->Init.WordLength != USART_WL_8BIT)
    {
        return 0U;
    }

    if ((huart->Init.StopBits != USART_STB_1BIT) &&
        (huart->Init.StopBits != USART_STB_2BIT))
    {
        return 0U;
    }

    if ((huart->Init.Parity != USART_PM_NONE) &&
        (huart->Init.Parity != USART_PM_EVEN) &&
        (huart->Init.Parity != USART_PM_ODD))
    {
        return 0U;
    }

    mode = huart->Init.Mode;

    if ((mode == 0UL) ||
        ((mode & (~BSP_UART_MODE_TX_RX)) != 0UL))
    {
        return 0U;
    }

    if (huart->Init.HardwareFlowControl !=
        BSP_UART_HWCONTROL_NONE)
    {
        return 0U;
    }

    return 1U;
}


/*
 * 等待UART标志位。
 *
 * Timeout单位为轮询次数。
 */
static BSP_UART_StatusTypeDef BSP_UART_WaitFlag(
    BSP_UART_HandleTypeDef *huart,
    usart_flag_enum Flag,
    FlagStatus ExpectedState,
    uint32_t Timeout)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_ERROR;
    }

    while (usart_flag_get(
               huart->Instance,
               Flag) != ExpectedState)
    {
        if (Timeout != BSP_UART_WAIT_FOREVER)
        {
            if (Timeout == 0UL)
            {
                return BSP_UART_TIMEOUT;
            }

            Timeout--;
        }
    }

    return BSP_UART_OK;
}


/*
 * 获取UART接收错误。
 */
static uint32_t BSP_UART_ReadReceiveError(
    BSP_UART_HandleTypeDef *huart)
{
    uint32_t errorCode;

    errorCode = BSP_UART_ERROR_NONE;

    if (usart_flag_get(
            huart->Instance,
            USART_FLAG_PERR) == SET)
    {
        errorCode |= BSP_UART_ERROR_PARITY;
    }

    if (usart_flag_get(
            huart->Instance,
            USART_FLAG_NERR) == SET)
    {
        errorCode |= BSP_UART_ERROR_NOISE;
    }

    if (usart_flag_get(
            huart->Instance,
            USART_FLAG_FERR) == SET)
    {
        errorCode |= BSP_UART_ERROR_FRAME;
    }

    if (usart_flag_get(
            huart->Instance,
            USART_FLAG_ORERR) == SET)
    {
        errorCode |= BSP_UART_ERROR_OVERRUN;
    }

    return errorCode;
}


/*
 * PERR、NERR、FERR、ORERR通过依次读取
 * STAT0和DATA寄存器清除。
 */
static void BSP_UART_ClearReceiveError(
    BSP_UART_HandleTypeDef *huart)
{
    volatile uint32_t temporary;

    temporary = USART_STAT0(huart->Instance);
    temporary = USART_DATA(huart->Instance);

    (void)temporary;
}


/*
 * 初始化GPIO、外设时钟和NVIC。
 */
static void BSP_UART_MspInit(
    BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return;
    }

    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_USART2);

    /*
     * PB10 -> USART2_TX
     */
    gpio_init(
        BSP_UART_TX_GPIO_PORT,
        GPIO_MODE_AF_PP,
        GPIO_OSPEED_50MHZ,
        BSP_UART_TX_GPIO_PIN);

    /*
     * PB11 -> USART2_RX
     */
    gpio_init(
        BSP_UART_RX_GPIO_PORT,
        GPIO_MODE_IN_FLOATING,
        GPIO_OSPEED_50MHZ,
        BSP_UART_RX_GPIO_PIN);

    nvic_irq_enable(
        BSP_UART_IRQn,
        BSP_UART_IRQ_PREEMPT_PRIORITY,
        BSP_UART_IRQ_SUB_PRIORITY);
}


/*
 * 初始化USART2。
 */
BSP_UART_StatusTypeDef BSP_UART_Init(
    BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidInit(huart) == 0U)
    {
        return BSP_UART_ERROR;
    }

    huart->gState = BSP_UART_STATE_BUSY_TX;
    huart->RxState = BSP_UART_STATE_BUSY_RX;
    huart->ErrorCode = BSP_UART_ERROR_NONE;

    BSP_UART_MspInit(huart);

    usart_disable(huart->Instance);
    usart_deinit(huart->Instance);

    usart_baudrate_set(
        huart->Instance,
        huart->Init.BaudRate);

    usart_word_length_set(
        huart->Instance,
        huart->Init.WordLength);

    usart_stop_bit_set(
        huart->Instance,
        huart->Init.StopBits);

    usart_parity_config(
        huart->Instance,
        huart->Init.Parity);

    usart_hardware_flow_rts_config(
        huart->Instance,
        USART_RTS_DISABLE);

    usart_hardware_flow_cts_config(
        huart->Instance,
        USART_CTS_DISABLE);

    if ((huart->Init.Mode & BSP_UART_MODE_RX) != 0UL)
    {
        usart_receive_config(
            huart->Instance,
            USART_RECEIVE_ENABLE);
    }
    else
    {
        usart_receive_config(
            huart->Instance,
            USART_RECEIVE_DISABLE);
    }

    if ((huart->Init.Mode & BSP_UART_MODE_TX) != 0UL)
    {
        usart_transmit_config(
            huart->Instance,
            USART_TRANSMIT_ENABLE);
    }
    else
    {
        usart_transmit_config(
            huart->Instance,
            USART_TRANSMIT_DISABLE);
    }

    /*
     * 初始化时关闭所有由BSP管理的UART中断源。
     */
    usart_interrupt_disable(
        huart->Instance,
        USART_INT_RBNE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_PERR);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_ERR);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TC);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TBE);

    usart_dma_transmit_config(
        huart->Instance,
        USART_TRANSMIT_DMA_DISABLE);

    usart_enable(huart->Instance);

    huart->pTxBuffPtr = 0;
    huart->TxXferSize = 0UL;
    huart->TxXferCount = 0UL;

    huart->pRxBuffPtr = 0;
    huart->RxXferSize = 0UL;
    huart->RxXferCount = 0UL;

    huart->gState = BSP_UART_STATE_READY;
    huart->RxState = BSP_UART_STATE_READY;

    return BSP_UART_OK;
}


/*
 * 阻塞发送。
 */
BSP_UART_StatusTypeDef BSP_UART_Transmit(
    BSP_UART_HandleTypeDef *huart,
    const uint8_t *Data,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_UART_StatusTypeDef status;
    uint32_t index;

    if ((BSP_UART_IsValidHandle(huart) == 0U) ||
        ((Data == 0) && (Size != 0UL)))
    {
        return BSP_UART_ERROR;
    }

    if ((huart->Init.Mode & BSP_UART_MODE_TX) == 0UL)
    {
        return BSP_UART_ERROR;
    }

    if (Size == 0UL)
    {
        return BSP_UART_OK;
    }

    if (huart->gState != BSP_UART_STATE_READY)
    {
        return BSP_UART_BUSY;
    }

    huart->gState = BSP_UART_STATE_BUSY_TX;
    huart->ErrorCode = BSP_UART_ERROR_NONE;

    for (index = 0UL; index < Size; index++)
    {
        status = BSP_UART_WaitFlag(
            huart,
            USART_FLAG_TBE,
            SET,
            Timeout);

        if (status != BSP_UART_OK)
        {
            huart->gState = BSP_UART_STATE_READY;
            return status;
        }

        usart_data_transmit(
            huart->Instance,
            (uint16_t)Data[index]);
    }

    /*
     * 等待最后一个停止位发送完毕。
     */
    status = BSP_UART_WaitFlag(
        huart,
        USART_FLAG_TC,
        SET,
        Timeout);

    huart->gState = BSP_UART_STATE_READY;

    return status;
}


/*
 * 保持原API不变的非阻塞发送。
 *
 * USART2_TX硬件DMA固定使用DMA0 Channel1，与AS5047P的
 * SPI0_RX DMA冲突。这里改用TBE中断逐字节填充DATA，
 * 最后由TC中断确认停止位已经发送完成。
 */
BSP_UART_StatusTypeDef BSP_UART_Transmit_DMA(
    BSP_UART_HandleTypeDef *huart,
    const uint8_t *Data,
    uint32_t Size)
{
    if ((BSP_UART_IsValidHandle(huart) == 0U) ||
        ((Data == 0) && (Size != 0UL)))
    {
        return BSP_UART_ERROR;
    }

    if ((huart->Init.Mode & BSP_UART_MODE_TX) == 0UL)
    {
        return BSP_UART_ERROR;
    }

    if (Size == 0UL)
    {
        return BSP_UART_OK;
    }

    if (Size > BSP_UART_DMA_MAX_TRANSFER)
    {
        return BSP_UART_ERROR;
    }

    if (huart->gState != BSP_UART_STATE_READY)
    {
        return BSP_UART_BUSY;
    }

    huart->gState = BSP_UART_STATE_BUSY_TX_DMA;
    huart->ErrorCode = BSP_UART_ERROR_NONE;

    huart->pTxBuffPtr = Data;
    huart->TxXferSize = Size;
    huart->TxXferCount = Size;

    usart_dma_transmit_config(
        huart->Instance,
        USART_TRANSMIT_DMA_DISABLE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TBE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TC);

    usart_flag_clear(
        huart->Instance,
        USART_FLAG_TC);

    __DMB();

    usart_interrupt_enable(
        huart->Instance,
        USART_INT_TBE);

    return BSP_UART_OK;
}


/*
 * 终止由BSP_UART_Transmit_DMA()启动的非阻塞发送。
 */
BSP_UART_StatusTypeDef BSP_UART_AbortTransmit_DMA(
    BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_ERROR;
    }

    usart_dma_transmit_config(
        huart->Instance,
        USART_TRANSMIT_DMA_DISABLE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TBE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_TC);

    usart_interrupt_flag_clear(
        huart->Instance,
        USART_INT_FLAG_TC);

    huart->pTxBuffPtr = 0;
    huart->TxXferSize = 0UL;
    huart->TxXferCount = 0UL;

    huart->gState = BSP_UART_STATE_READY;

    return BSP_UART_OK;
}


/*
 * 阻塞接收。
 */
BSP_UART_StatusTypeDef BSP_UART_Receive(
    BSP_UART_HandleTypeDef *huart,
    uint8_t *Data,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_UART_StatusTypeDef status;
    uint32_t index;
    uint32_t errorCode;

    if ((BSP_UART_IsValidHandle(huart) == 0U) ||
        ((Data == 0) && (Size != 0UL)))
    {
        return BSP_UART_ERROR;
    }

    if ((huart->Init.Mode & BSP_UART_MODE_RX) == 0UL)
    {
        return BSP_UART_ERROR;
    }

    if (Size == 0UL)
    {
        return BSP_UART_OK;
    }

    if (huart->RxState != BSP_UART_STATE_READY)
    {
        return BSP_UART_BUSY;
    }

    huart->RxState = BSP_UART_STATE_BUSY_RX;
    huart->ErrorCode = BSP_UART_ERROR_NONE;

    for (index = 0UL; index < Size; index++)
    {
        status = BSP_UART_WaitFlag(
            huart,
            USART_FLAG_RBNE,
            SET,
            Timeout);

        if (status != BSP_UART_OK)
        {
            huart->RxState = BSP_UART_STATE_READY;
            return status;
        }

        errorCode = BSP_UART_ReadReceiveError(huart);

        if (errorCode != BSP_UART_ERROR_NONE)
        {
            huart->ErrorCode = errorCode;

            BSP_UART_ClearReceiveError(huart);

            huart->RxState = BSP_UART_STATE_READY;

            return BSP_UART_ERROR;
        }

        Data[index] =
            (uint8_t)usart_data_receive(
                huart->Instance);
    }

    huart->RxState = BSP_UART_STATE_READY;

    return BSP_UART_OK;
}


/*
 * 启动中断接收。
 */
BSP_UART_StatusTypeDef BSP_UART_Receive_IT(
    BSP_UART_HandleTypeDef *huart,
    uint8_t *Data,
    uint32_t Size)
{
    if ((BSP_UART_IsValidHandle(huart) == 0U) ||
        (Data == 0) ||
        (Size == 0UL))
    {
        return BSP_UART_ERROR;
    }

    if ((huart->Init.Mode & BSP_UART_MODE_RX) == 0UL)
    {
        return BSP_UART_ERROR;
    }

    if (huart->RxState != BSP_UART_STATE_READY)
    {
        return BSP_UART_BUSY;
    }

    huart->pRxBuffPtr = Data;
    huart->RxXferSize = Size;
    huart->RxXferCount = Size;

    huart->ErrorCode = BSP_UART_ERROR_NONE;
    huart->RxState = BSP_UART_STATE_BUSY_RX;

    usart_interrupt_enable(
        huart->Instance,
        USART_INT_PERR);

    usart_interrupt_enable(
        huart->Instance,
        USART_INT_ERR);

    usart_interrupt_enable(
        huart->Instance,
        USART_INT_RBNE);

    return BSP_UART_OK;
}


/*
 * 终止中断接收。
 */
BSP_UART_StatusTypeDef BSP_UART_AbortReceive_IT(
    BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_ERROR;
    }

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_RBNE);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_PERR);

    usart_interrupt_disable(
        huart->Instance,
        USART_INT_ERR);

    huart->pRxBuffPtr = 0;
    huart->RxXferSize = 0UL;
    huart->RxXferCount = 0UL;

    huart->RxState = BSP_UART_STATE_READY;

    return BSP_UART_OK;
}


/*
 * 保留的旧兼容入口。
 * USART2非阻塞发送已改由USART2_IRQHandler处理。
 */
void BSP_UART_DMA_IRQHandler(
    BSP_UART_HandleTypeDef *huart)
{
    (void)huart;
}


/*
 * USART2中断处理：
 *
 * 1. 中断接收
 * 2. 接收错误
 * 3. 兼容Transmit_DMA接口的TBE/TC非阻塞发送
 */
void BSP_UART_IRQHandler(
    BSP_UART_HandleTypeDef *huart)
{
    uint32_t errorCode;
    uint8_t txCompleted;

    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return;
    }

    /*
     * 只在中断接收正在运行时处理接收错误。
     * 避免发送TC中断受到旧接收标志影响。
     */
    if (huart->RxState == BSP_UART_STATE_BUSY_RX)
    {
        errorCode = BSP_UART_ReadReceiveError(huart);

        if (errorCode != BSP_UART_ERROR_NONE)
        {
            huart->ErrorCode |= errorCode;

            BSP_UART_ClearReceiveError(huart);

            usart_interrupt_disable(
                huart->Instance,
                USART_INT_RBNE);

            usart_interrupt_disable(
                huart->Instance,
                USART_INT_PERR);

            usart_interrupt_disable(
                huart->Instance,
                USART_INT_ERR);

            huart->pRxBuffPtr = 0;
            huart->RxXferSize = 0UL;
            huart->RxXferCount = 0UL;

            huart->RxState = BSP_UART_STATE_READY;

            BSP_UART_ErrorCallback(huart);
        }
    }

    /*
     * 接收寄存器非空。
     */
    if (usart_interrupt_flag_get(
            huart->Instance,
            USART_INT_FLAG_RBNE) == SET)
    {
        if ((huart->RxState == BSP_UART_STATE_BUSY_RX) &&
            (huart->pRxBuffPtr != 0) &&
            (huart->RxXferCount != 0UL))
        {
            *huart->pRxBuffPtr =
                (uint8_t)usart_data_receive(
                    huart->Instance);

            huart->pRxBuffPtr++;
            huart->RxXferCount--;

            if (huart->RxXferCount == 0UL)
            {
                usart_interrupt_disable(
                    huart->Instance,
                    USART_INT_RBNE);

                usart_interrupt_disable(
                    huart->Instance,
                    USART_INT_PERR);

                usart_interrupt_disable(
                    huart->Instance,
                    USART_INT_ERR);

                huart->pRxBuffPtr = 0;
                huart->RxXferSize = 0UL;
                huart->RxState = BSP_UART_STATE_READY;

                BSP_UART_RxCpltCallback(huart);
            }
        }
        else
        {
            /*
             * 没有有效接收任务时读取并丢弃。
             */
            (void)usart_data_receive(
                huart->Instance);
        }
    }

    /*
     * 发送数据寄存器为空：写入下一个字节。
     * 最后一个字节写入后关闭TBE，改等TC中断。
     */
    if (usart_interrupt_flag_get(
            huart->Instance,
            USART_INT_FLAG_TBE) == SET)
    {
        if ((huart->gState == BSP_UART_STATE_BUSY_TX_DMA) &&
            (huart->pTxBuffPtr != 0) &&
            (huart->TxXferCount != 0UL))
        {
            usart_data_transmit(
                huart->Instance,
                (uint16_t)(*huart->pTxBuffPtr));

            huart->pTxBuffPtr++;
            huart->TxXferCount--;

            if (huart->TxXferCount == 0UL)
            {
                usart_interrupt_disable(
                    huart->Instance,
                    USART_INT_TBE);

                usart_interrupt_enable(
                    huart->Instance,
                    USART_INT_TC);
            }
        }
        else
        {
            usart_interrupt_disable(
                huart->Instance,
                USART_INT_TBE);
        }
    }

    /*
     * USART已发送完最后一个停止位。
     */
    if (usart_interrupt_flag_get(
            huart->Instance,
            USART_INT_FLAG_TC) == SET)
    {
        usart_interrupt_disable(
            huart->Instance,
            USART_INT_TC);

        usart_interrupt_flag_clear(
            huart->Instance,
            USART_INT_FLAG_TC);

        txCompleted = 0U;

        if (huart->gState ==
            BSP_UART_STATE_BUSY_TX_DMA)
        {
            huart->pTxBuffPtr = 0;
            huart->TxXferSize = 0UL;
            huart->TxXferCount = 0UL;

            huart->gState = BSP_UART_STATE_READY;
            txCompleted = 1U;
        }

        if (txCompleted != 0U)
        {
            BSP_UART_TxCpltCallback(huart);
        }
    }
}


/*
 * 获取发送状态。
 */
BSP_UART_StateTypeDef BSP_UART_GetTxState(
    const BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_STATE_ERROR;
    }

    return huart->gState;
}


/*
 * 获取接收状态。
 */
BSP_UART_StateTypeDef BSP_UART_GetRxState(
    const BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_STATE_ERROR;
    }

    return huart->RxState;
}


/*
 * 获取错误码。
 */
uint32_t BSP_UART_GetError(
    const BSP_UART_HandleTypeDef *huart)
{
    if (BSP_UART_IsValidHandle(huart) == 0U)
    {
        return BSP_UART_ERROR_DMA;
    }

    return huart->ErrorCode;
}


/*
 * 实际中断入口。
 *
 * 已经放在bsp_uart.c中，不要再在gd32f30x_it.c
 * 中重复定义。
 */
void USART2_IRQHandler(void)
{
    BSP_UART_IRQHandler(&huart1);
}


/*
 * 弱发送完成回调。
 */
__attribute__((weak))
void BSP_UART_TxCpltCallback(
    BSP_UART_HandleTypeDef *huart)
{
    (void)huart;
}


/*
 * 弱接收完成回调。
 */
__attribute__((weak))
void BSP_UART_RxCpltCallback(
    BSP_UART_HandleTypeDef *huart)
{
    (void)huart;
}


/*
 * 弱错误回调。
 */
__attribute__((weak))
void BSP_UART_ErrorCallback(
    BSP_UART_HandleTypeDef *huart)
{
    (void)huart;
}


#if (BSP_UART_ENABLE_PRINTF_RETARGET == 1U)

/*
 * 没有使用MicroLIB时关闭半主机。
 *
 * 开启MicroLIB后会定义__MICROLIB，
 * 下面部分自动跳过，只保留fputc。
 */
#if defined(__CC_ARM) && !defined(__MICROLIB)

#pragma import(__use_no_semihosting)

struct __FILE
{
    int handle;
};

FILE __stdout;

void _sys_exit(int returnCode)
{
    (void)returnCode;
}

void _ttywrch(int character)
{
    uint8_t data;

    data = (uint8_t)character;

    (void)BSP_UART_Transmit(
        &huart1,
        &data,
        1UL,
        BSP_UART_WAIT_FOREVER);
}

#endif /* __CC_ARM && !__MICROLIB */


/*
 * printf仍然使用阻塞发送。
 *
 * 不要在ADC、FOC等高频中断中调用printf。
 */
int fputc(int character, FILE *stream)
{
    uint8_t data;

    (void)stream;

    data = (uint8_t)character;

    if (BSP_UART_Transmit(
            &huart1,
            &data,
            1UL,
            BSP_UART_WAIT_FOREVER) != BSP_UART_OK)
    {
        return EOF;
    }

    return character;
}

#endif /* BSP_UART_ENABLE_PRINTF_RETARGET */
