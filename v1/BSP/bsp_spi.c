#include "bsp_spi.h"

#include "gd32f30x_rcu.h"
#include "gd32f30x_gpio.h"

/*
 * 配置与参考STM32工程一致：
 *
 * 主机、全双工、16位、软件NSS、MSB first
 * CPOL = 0
 * CPHA = 第二个边沿
 * SPI Mode 1
 */
BSP_SPI_HandleTypeDef hspi0 =
{
    SPI0,
    {
        SPI_MASTER,
        SPI_TRANSMODE_FULLDUPLEX,
        SPI_FRAMESIZE_16BIT,
        SPI_CK_PL_LOW_PH_2EDGE,
        SPI_NSS_SOFT,
        BSP_SPI_CLOCK_PRESCALER,
        SPI_ENDIAN_MSB
    },
    BSP_SPI_STATE_RESET
};

static uint8_t BSP_SPI_IsValidHandle(
    const BSP_SPI_HandleTypeDef *hspi);

static void BSP_SPI_MspInit(
    BSP_SPI_HandleTypeDef *hspi);

static BSP_SPI_StatusTypeDef BSP_SPI_WaitFlag(
    BSP_SPI_HandleTypeDef *hspi,
    uint32_t Flag,
    FlagStatus ExpectedState,
    uint32_t Timeout);

static BSP_SPI_StatusTypeDef BSP_SPI_Transfer(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *TxData,
    uint16_t *RxData,
    uint32_t Size,
    uint32_t Timeout);


/*
 * 检查SPI句柄。
 */
static uint8_t BSP_SPI_IsValidHandle(
    const BSP_SPI_HandleTypeDef *hspi)
{
    if (hspi == 0)
    {
        return 0U;
    }

    if (hspi->Instance != SPI0)
    {
        return 0U;
    }

    return 1U;
}


/*
 * 等待SPI标志位。
 *
 * Timeout单位为轮询循环次数。
 */
static BSP_SPI_StatusTypeDef BSP_SPI_WaitFlag(
    BSP_SPI_HandleTypeDef *hspi,
    uint32_t Flag,
    FlagStatus ExpectedState,
    uint32_t Timeout)
{
    if (BSP_SPI_IsValidHandle(hspi) == 0U)
    {
        return BSP_SPI_ERROR;
    }

    while (spi_i2s_flag_get(hspi->Instance, Flag) !=
           ExpectedState)
    {
        if (Timeout != BSP_SPI_WAIT_FOREVER)
        {
            if (Timeout == 0UL)
            {
                return BSP_SPI_TIMEOUT;
            }

            Timeout--;
        }
    }

    return BSP_SPI_OK;
}


/*
 * SPI GPIO和时钟初始化。
 */
static void BSP_SPI_MspInit(
    BSP_SPI_HandleTypeDef *hspi)
{
    if (BSP_SPI_IsValidHandle(hspi) == 0U)
    {
        return;
    }

    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_SPI0);

    /*
     * PB3/PB4/PA15默认被JTAG占用。
     *
     * 禁用JTAG-DP，但保留SW-DP：
     *   PA13 -> SWDIO
     *   PA14 -> SWCLK
     */
    gpio_pin_remap_config(
        GPIO_SWJ_SWDPENABLE_REMAP,
        ENABLE);

    /*
     * SPI0重映射：
     *
     * 默认：
     *   PA5 -> SCK
     *   PA6 -> MISO
     *   PA7 -> MOSI
     *
     * 重映射后：
     *   PB3 -> SCK
     *   PB4 -> MISO
     *   PB5 -> MOSI
     */
    gpio_pin_remap_config(
        GPIO_SPI0_REMAP,
        ENABLE);

    /*
     * 先将CS的输出数据寄存器置高，再配置为输出，
     * 避免初始化时产生低脉冲。
     */
    gpio_bit_set(
        BSP_SPI_CS_GPIO,
        BSP_SPI_CS_PIN);

    gpio_init(
        BSP_SPI_CS_GPIO,
        GPIO_MODE_OUT_PP,
        GPIO_OSPEED_50MHZ,
        BSP_SPI_CS_PIN);

    /*
     * SCK和MOSI由SPI外设驱动。
     */
    gpio_init(
        GPIOB,
        GPIO_MODE_AF_PP,
        GPIO_OSPEED_50MHZ,
        BSP_SPI_SCK_PIN |
        BSP_SPI_MOSI_PIN);

    /*
     * MISO为输入。
     */
    gpio_init(
        BSP_SPI_MISO_GPIO,
        GPIO_MODE_IN_FLOATING,
        GPIO_OSPEED_50MHZ,
        BSP_SPI_MISO_PIN);
}


/*
 * 初始化SPI0。
 */
BSP_SPI_StatusTypeDef BSP_SPI_Init(
    BSP_SPI_HandleTypeDef *hspi)
{
    spi_parameter_struct spiInit;

    if (BSP_SPI_IsValidHandle(hspi) == 0U)
    {
        return BSP_SPI_ERROR;
    }

    BSP_SPI_MspInit(hspi);

    spi_disable(hspi->Instance);
    spi_i2s_deinit(hspi->Instance);

    spi_struct_para_init(&spiInit);

    spiInit.device_mode =
        hspi->Init.Mode;

    spiInit.trans_mode =
        hspi->Init.Direction;

    spiInit.frame_size =
        hspi->Init.DataSize;

    spiInit.clock_polarity_phase =
        hspi->Init.ClockPolarityPhase;

    spiInit.nss =
        hspi->Init.NSS;

    spiInit.prescale =
        hspi->Init.BaudRatePrescaler;

    spiInit.endian =
        hspi->Init.FirstBit;

    spi_init(
        hspi->Instance,
        &spiInit);

    /*
     * 软件NSS模式下，将内部NSS保持为高。
     * 外部PA15作为实际片选。
     */
    spi_nss_internal_high(hspi->Instance);

    /*
     * 不使用硬件CRC。
     */
    spi_crc_off(hspi->Instance);

    spi_enable(hspi->Instance);

    /*
     * 清除接收寄存器中可能存在的旧数据。
     */
    while (spi_i2s_flag_get(
               hspi->Instance,
               SPI_FLAG_RBNE) == SET)
    {
        (void)spi_i2s_data_receive(hspi->Instance);
    }

    BSP_SPI_CS_Deselect();

    hspi->State = BSP_SPI_STATE_READY;

    return BSP_SPI_OK;
}


/*
 * 软件片选拉低。
 */
void BSP_SPI_CS_Select(void)
{
    gpio_bit_reset(
        BSP_SPI_CS_GPIO,
        BSP_SPI_CS_PIN);
}


/*
 * 软件片选拉高。
 */
void BSP_SPI_CS_Deselect(void)
{
    gpio_bit_set(
        BSP_SPI_CS_GPIO,
        BSP_SPI_CS_PIN);
}


/*
 * 内部通用全双工传输。
 *
 * TxData为空：
 *   发送0xFFFF，用于产生接收时钟。
 *
 * RxData为空：
 *   接收到的数据被读取并丢弃，防止RXORERR溢出。
 */
static BSP_SPI_StatusTypeDef BSP_SPI_Transfer(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *TxData,
    uint16_t *RxData,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_SPI_StatusTypeDef status;
    uint32_t index;
    uint16_t txWord;
    uint16_t rxWord;

    if (BSP_SPI_IsValidHandle(hspi) == 0U)
    {
        return BSP_SPI_ERROR;
    }

    if (Size == 0UL)
    {
        return BSP_SPI_OK;
    }

    if ((TxData == 0) && (RxData == 0))
    {
        return BSP_SPI_ERROR;
    }

    for (index = 0UL; index < Size; index++)
    {
        /*
         * 等待发送寄存器为空。
         */
        status = BSP_SPI_WaitFlag(
            hspi,
            SPI_FLAG_TBE,
            SET,
            Timeout);

        if (status != BSP_SPI_OK)
        {
            return status;
        }

        if (TxData != 0)
        {
            txWord = TxData[index];
        }
        else
        {
            txWord = BSP_SPI_DUMMY_DATA;
        }

        spi_i2s_data_transmit(
            hspi->Instance,
            txWord);

        /*
         * 全双工SPI每发送一帧，也会接收到一帧。
         */
        status = BSP_SPI_WaitFlag(
            hspi,
            SPI_FLAG_RBNE,
            SET,
            Timeout);

        if (status != BSP_SPI_OK)
        {
            return status;
        }

        rxWord = spi_i2s_data_receive(
            hspi->Instance);

        if (RxData != 0)
        {
            RxData[index] = rxWord;
        }
    }

    /*
     * 等待发送缓冲区为空。
     */
    status = BSP_SPI_WaitFlag(
        hspi,
        SPI_FLAG_TBE,
        SET,
        Timeout);

    if (status != BSP_SPI_OK)
    {
        return status;
    }

    /*
     * 等待SPI总线真正停止。
     * 不能只等待TBE，否则最后一帧可能仍在移位输出。
     */
    status = BSP_SPI_WaitFlag(
        hspi,
        SPI_FLAG_TRANS,
        RESET,
        Timeout);

    if (status != BSP_SPI_OK)
    {
        return status;
    }

    /*
     * 正常情况下不会出现这些错误。
     */
    if (spi_i2s_flag_get(
            hspi->Instance,
            SPI_FLAG_CONFERR) == SET)
    {
        return BSP_SPI_ERROR;
    }

    if (spi_i2s_flag_get(
            hspi->Instance,
            SPI_FLAG_RXORERR) == SET)
    {
        /*
         * 读取DATA和STAT，解除溢出状态。
         */
        (void)spi_i2s_data_receive(hspi->Instance);
        (void)SPI_STAT(hspi->Instance);

        return BSP_SPI_ERROR;
    }

    return BSP_SPI_OK;
}


/*
 * 发送16位数据。
 */
BSP_SPI_StatusTypeDef BSP_SPI_Transmit(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *Data,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_SPI_StatusTypeDef status;

    if ((BSP_SPI_IsValidHandle(hspi) == 0U) ||
        ((Data == 0) && (Size != 0UL)))
    {
        return BSP_SPI_ERROR;
    }

    if (hspi->State != BSP_SPI_STATE_READY)
    {
        return BSP_SPI_BUSY;
    }

    hspi->State = BSP_SPI_STATE_BUSY_TX;

    status = BSP_SPI_Transfer(
        hspi,
        Data,
        0,
        Size,
        Timeout);

    if (status == BSP_SPI_OK)
    {
        hspi->State = BSP_SPI_STATE_READY;
    }
    else
    {
        hspi->State = BSP_SPI_STATE_ERROR;
    }

    return status;
}


/*
 * 接收16位数据。
 */
BSP_SPI_StatusTypeDef BSP_SPI_Receive(
    BSP_SPI_HandleTypeDef *hspi,
    uint16_t *Data,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_SPI_StatusTypeDef status;

    if ((BSP_SPI_IsValidHandle(hspi) == 0U) ||
        ((Data == 0) && (Size != 0UL)))
    {
        return BSP_SPI_ERROR;
    }

    if (hspi->State != BSP_SPI_STATE_READY)
    {
        return BSP_SPI_BUSY;
    }

    hspi->State = BSP_SPI_STATE_BUSY_RX;

    status = BSP_SPI_Transfer(
        hspi,
        0,
        Data,
        Size,
        Timeout);

    if (status == BSP_SPI_OK)
    {
        hspi->State = BSP_SPI_STATE_READY;
    }
    else
    {
        hspi->State = BSP_SPI_STATE_ERROR;
    }

    return status;
}


/*
 * 全双工发送并接收。
 */
BSP_SPI_StatusTypeDef BSP_SPI_TransmitReceive(
    BSP_SPI_HandleTypeDef *hspi,
    const uint16_t *TxData,
    uint16_t *RxData,
    uint32_t Size,
    uint32_t Timeout)
{
    BSP_SPI_StatusTypeDef status;

    if ((BSP_SPI_IsValidHandle(hspi) == 0U) ||
        ((TxData == 0) && (Size != 0UL)) ||
        ((RxData == 0) && (Size != 0UL)))
    {
        return BSP_SPI_ERROR;
    }

    if (hspi->State != BSP_SPI_STATE_READY)
    {
        return BSP_SPI_BUSY;
    }

    hspi->State = BSP_SPI_STATE_BUSY_TX_RX;

    status = BSP_SPI_Transfer(
        hspi,
        TxData,
        RxData,
        Size,
        Timeout);

    if (status == BSP_SPI_OK)
    {
        hspi->State = BSP_SPI_STATE_READY;
    }
    else
    {
        hspi->State = BSP_SPI_STATE_ERROR;
    }

    return status;
}


/*
 * 单个16位数据帧收发。
 */
BSP_SPI_StatusTypeDef BSP_SPI_TransmitReceive16(
    BSP_SPI_HandleTypeDef *hspi,
    uint16_t TxData,
    uint16_t *RxData,
    uint32_t Timeout)
{
    if (RxData == 0)
    {
        return BSP_SPI_ERROR;
    }

    return BSP_SPI_TransmitReceive(
        hspi,
        &TxData,
        RxData,
        1UL,
        Timeout);
}
