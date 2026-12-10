#include "DRV8323_driver.h"

#include "bsp_spi.h"

#include "gd32f30x_gpio.h"
#include "gd32f30x_rcu.h"

/* DRV8323RS board pins. */
#define DRV8323_SCK_GPIO                 GPIOA
#define DRV8323_SCK_PIN                  GPIO_PIN_5
#define DRV8323_MISO_GPIO                GPIOA
#define DRV8323_MISO_PIN                 GPIO_PIN_6
#define DRV8323_MOSI_GPIO                GPIOA
#define DRV8323_MOSI_PIN                 GPIO_PIN_7
#define DRV8323_CS_GPIO                  GPIOB
#define DRV8323_CS_PIN                   GPIO_PIN_0
#define DRV8323_CAL_GPIO                 GPIOA
#define DRV8323_CAL_PIN                  GPIO_PIN_11
#define DRV8323_ENABLE_GPIO              GPIOA
#define DRV8323_ENABLE_PIN               GPIO_PIN_12
#define DRV8323_NFAULT_GPIO              GPIOB
#define DRV8323_NFAULT_PIN               GPIO_PIN_7

#define DRV8323_SPI_TIMEOUT              BSP_SPI_TIMEOUT_DEFAULT
#define DRV8323_SPI_PRESCALER            SPI_PSC_64
#define DRV8323_WAKE_DELAY_US             1000UL
#define DRV8323_CS_SETUP_HOLD_NS          100UL
#define DRV8323_CS_HIGH_NS                500UL

#define DRV8323_DRIVER_CONTROL_MASK       0x03FFU
#define DRV8323_GATE_DRIVE_HS_DATA_MASK   0x00FFU
#define DRV8323_GATE_DRIVE_LS_MASK        0x07FFU
#define DRV8323_OCP_CONTROL_MASK          0x07FFU
#define DRV8323_CSA_CONTROL_MASK          0x07FFU

static uint32_t s_cyclesPerMicrosecond;

static void DRV8323_BoardInit(void);
static void DRV8323_DelayCycles(uint32_t Cycles);
static void DRV8323_DelayUs(uint32_t Microseconds);
static void DRV8323_DelayNs(uint32_t Nanoseconds);
static DRV8323_StatusTypeDef DRV8323_TransferFrame(
    uint16_t TxData,
    uint16_t *RxData);
static DRV8323_StatusTypeDef DRV8323_MapSPIStatus(
    BSP_SPI_StatusTypeDef Status);
static DRV8323_StatusTypeDef DRV8323_WriteAndVerify(
    DRV8323_RegisterTypeDef Register,
    uint16_t Data,
    uint16_t VerifyMask);

static void DRV8323_DelayCycles(uint32_t Cycles)
{
    uint32_t start;

    start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < Cycles)
    {
    }
}

static void DRV8323_DelayUs(uint32_t Microseconds)
{
    DRV8323_DelayCycles(s_cyclesPerMicrosecond * Microseconds);
}

static void DRV8323_DelayNs(uint32_t Nanoseconds)
{
    uint32_t cycles;

    cycles = (uint32_t)(((s_cyclesPerMicrosecond * Nanoseconds) +
                         999UL) /
                        1000UL);
    if (cycles == 0UL)
    {
        cycles = 1UL;
    }
    DRV8323_DelayCycles(cycles);
}

static void DRV8323_BoardInit(void)
{
    rcu_periph_clock_enable(RCU_AF);
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_SPI0);

    /* Set safe output levels before changing the pin modes. */
    gpio_bit_set(DRV8323_CS_GPIO, DRV8323_CS_PIN);
    gpio_bit_reset(DRV8323_CAL_GPIO, DRV8323_CAL_PIN);
    gpio_bit_reset(DRV8323_ENABLE_GPIO, DRV8323_ENABLE_PIN);

    gpio_init(
        DRV8323_CS_GPIO,
        GPIO_MODE_OUT_PP,
        GPIO_OSPEED_50MHZ,
        DRV8323_CS_PIN);

    gpio_init(
        GPIOA,
        GPIO_MODE_OUT_PP,
        GPIO_OSPEED_50MHZ,
        DRV8323_CAL_PIN | DRV8323_ENABLE_PIN);

    gpio_init(
        GPIOA,
        GPIO_MODE_AF_PP,
        GPIO_OSPEED_50MHZ,
        DRV8323_SCK_PIN | DRV8323_MOSI_PIN);

    gpio_init(
        DRV8323_MISO_GPIO,
        GPIO_MODE_IN_FLOATING,
        GPIO_OSPEED_50MHZ,
        DRV8323_MISO_PIN);

    /* nFAULT has an external 10-kohm pullup on the board. */
    gpio_init(
        DRV8323_NFAULT_GPIO,
        GPIO_MODE_IN_FLOATING,
        GPIO_OSPEED_50MHZ,
        DRV8323_NFAULT_PIN);
}

static DRV8323_StatusTypeDef DRV8323_MapSPIStatus(
    BSP_SPI_StatusTypeDef Status)
{
    if (Status == BSP_SPI_OK)
    {
        return DRV8323_OK;
    }
    if (Status == BSP_SPI_BUSY)
    {
        return DRV8323_BUSY;
    }
    if (Status == BSP_SPI_TIMEOUT)
    {
        return DRV8323_TIMEOUT;
    }
    return DRV8323_ERROR;
}

/*
 * Transfer exactly one 16-bit DRV8323 frame.
 *
 * SPI0 mode is already Mode 1, 16-bit, MSB-first and 7.5 MHz in bsp_spi.
 * Interrupts are masked for the short transaction so the AS5047P DMA request
 * cannot start while SPI0 is temporarily routed to PA5/PA6/PA7.
 */
static DRV8323_StatusTypeDef DRV8323_TransferFrame(
    uint16_t TxData,
    uint16_t *RxData)
{
    BSP_SPI_StatusTypeDef spiStatus;
    uint32_t primask;
    uint32_t savedPrescaler;
    uint32_t wasRemapped;

    if (RxData == 0)
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (hspi0.State != BSP_SPI_STATE_READY)
    {
        __set_PRIMASK(primask);
        return DRV8323_BUSY;
    }

    wasRemapped = AFIO_PCF0 & AFIO_PCF0_SPI0_REMAP;
    gpio_pin_remap_config(GPIO_SPI0_REMAP, DISABLE);

    /*
     * DRV8323 SDO is open drain.  With the board's 4.7-kohm pullup, the
     * 7.5-MHz clock used by the AS5047P does not leave enough time for some
     * low-to-high SDO transitions.  Temporarily use 120 MHz / 64 = 1.875 MHz
     * for DRV8323 transactions, then restore the encoder clock setting.
     */
    savedPrescaler = SPI_CTL0(hspi0.Instance) & SPI_CTL0_PSC;
    spi_disable(hspi0.Instance);
    SPI_CTL0(hspi0.Instance) =
        (SPI_CTL0(hspi0.Instance) & ~SPI_CTL0_PSC) |
        DRV8323_SPI_PRESCALER;
    spi_enable(hspi0.Instance);

    gpio_bit_reset(DRV8323_CS_GPIO, DRV8323_CS_PIN);
    DRV8323_DelayNs(DRV8323_CS_SETUP_HOLD_NS);

    spiStatus = BSP_SPI_TransmitReceive16(
        &hspi0,
        TxData,
        RxData,
        DRV8323_SPI_TIMEOUT);

    DRV8323_DelayNs(DRV8323_CS_SETUP_HOLD_NS);
    gpio_bit_set(DRV8323_CS_GPIO, DRV8323_CS_PIN);
    DRV8323_DelayNs(DRV8323_CS_HIGH_NS);

    spi_disable(hspi0.Instance);
    SPI_CTL0(hspi0.Instance) =
        (SPI_CTL0(hspi0.Instance) & ~SPI_CTL0_PSC) |
        savedPrescaler;
    spi_enable(hspi0.Instance);

    if (wasRemapped != 0UL)
    {
        gpio_pin_remap_config(GPIO_SPI0_REMAP, ENABLE);
    }

    __set_PRIMASK(primask);
    return DRV8323_MapSPIStatus(spiStatus);
}

void DRV8323_GetDefaultConfig(
    DRV8323_ConfigTypeDef *Config)
{
    if (Config == 0)
    {
        return;
    }

    Config->DriverControl = DRV8323_RESET_DRIVER_CONTROL;
    Config->GateDriveHS = DRV8323_RESET_GATE_DRIVE_HS;
    Config->GateDriveLS = DRV8323_RESET_GATE_DRIVE_LS;
    Config->OCPControl = DRV8323_RESET_OCP_CONTROL;
    Config->CSAControl = DRV8323_RESET_CSA_CONTROL;
    Config->LockAfterWrite = 0U;
}

DRV8323_StatusTypeDef DRV8323_Init(
    const DRV8323_ConfigTypeDef *Config)
{
    BSP_SPI_StatusTypeDef spiStatus;
    DRV8323_StatusTypeDef status;
    uint16_t status1;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_cyclesPerMicrosecond =
        (SystemCoreClock + 999999UL) / 1000000UL;

    if ((hspi0.State == BSP_SPI_STATE_BUSY_TX) ||
        (hspi0.State == BSP_SPI_STATE_BUSY_RX) ||
        (hspi0.State == BSP_SPI_STATE_BUSY_TX_RX))
    {
        return DRV8323_BUSY;
    }

    DRV8323_BoardInit();

    if (hspi0.State != BSP_SPI_STATE_READY)
    {
        spiStatus = BSP_SPI_Init(&hspi0);
        if (spiStatus != BSP_SPI_OK)
        {
            return DRV8323_MapSPIStatus(spiStatus);
        }
    }

    /* The DRV8323 requires SPI Mode 1, 16-bit frames and MSB first. */
    if ((hspi0.Init.DataSize != SPI_FRAMESIZE_16BIT) ||
        (hspi0.Init.ClockPolarityPhase != SPI_CK_PL_LOW_PH_2EDGE) ||
        (hspi0.Init.FirstBit != SPI_ENDIAN_MSB))
    {
        return DRV8323_ERROR;
    }

    status = DRV8323_Enable();
    if (status != DRV8323_OK)
    {
        return status;
    }

    /* A status read confirms that the enabled device answers on SPI. */
    status = DRV8323_ReadRegister(
        DRV8323_REG_FAULT_STATUS_1,
        &status1);
    if (status != DRV8323_OK)
    {
        return status;
    }

    if (Config != 0)
    {
        return DRV8323_ApplyConfig(Config);
    }

    return DRV8323_OK;
}

DRV8323_StatusTypeDef DRV8323_ReadRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t *Data)
{
    DRV8323_StatusTypeDef status;
    uint16_t command;
    uint16_t response;

    if ((Data == 0) ||
        ((uint32_t)Register > (uint32_t)DRV8323_REG_CSA_CONTROL))
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    command = (uint16_t)(DRV8323_SPI_READ |
                         (((uint16_t)Register <<
                           DRV8323_SPI_ADDRESS_SHIFT) &
                          DRV8323_SPI_ADDRESS_MASK));

    status = DRV8323_TransferFrame(command, &response);
    if (status == DRV8323_OK)
    {
        *Data = response & DRV8323_SPI_DATA_MASK;
    }
    return status;
}

DRV8323_StatusTypeDef DRV8323_WriteRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t Data,
    uint16_t *PreviousData)
{
    DRV8323_StatusTypeDef status;
    uint16_t command;
    uint16_t response;

    if (((uint32_t)Register < (uint32_t)DRV8323_REG_DRIVER_CONTROL) ||
        ((uint32_t)Register > (uint32_t)DRV8323_REG_CSA_CONTROL) ||
        ((Data & ~DRV8323_SPI_DATA_MASK) != 0U))
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    command = (uint16_t)(DRV8323_SPI_WRITE |
                         (((uint16_t)Register <<
                           DRV8323_SPI_ADDRESS_SHIFT) &
                          DRV8323_SPI_ADDRESS_MASK) |
                         Data);

    status = DRV8323_TransferFrame(command, &response);
    if ((status == DRV8323_OK) && (PreviousData != 0))
    {
        *PreviousData = response & DRV8323_SPI_DATA_MASK;
    }
    return status;
}

DRV8323_StatusTypeDef DRV8323_UpdateRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t Mask,
    uint16_t Value)
{
    DRV8323_StatusTypeDef status;
    uint16_t data;

    if (((Mask | Value) & ~DRV8323_SPI_DATA_MASK) != 0U)
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    status = DRV8323_ReadRegister(Register, &data);
    if (status != DRV8323_OK)
    {
        return status;
    }

    data = (uint16_t)((data & ~Mask) | (Value & Mask));
    return DRV8323_WriteRegister(Register, data, 0);
}

static DRV8323_StatusTypeDef DRV8323_WriteAndVerify(
    DRV8323_RegisterTypeDef Register,
    uint16_t Data,
    uint16_t VerifyMask)
{
    DRV8323_StatusTypeDef status;
    uint16_t readback;

    status = DRV8323_WriteRegister(Register, Data, 0);
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_ReadRegister(Register, &readback);
    if (status != DRV8323_OK)
    {
        return status;
    }

    if ((readback & VerifyMask) != (Data & VerifyMask))
    {
        return DRV8323_VERIFY_ERROR;
    }
    return DRV8323_OK;
}

DRV8323_StatusTypeDef DRV8323_ApplyConfig(
    const DRV8323_ConfigTypeDef *Config)
{
    DRV8323_StatusTypeDef status;
    uint16_t currentGateDriveHS;
    uint16_t gateDriveHS;

    if (Config == 0)
    {
        return DRV8323_INVALID_ARGUMENT;
    }
    if (((Config->DriverControl & ~DRV8323_DRIVER_CONTROL_MASK) != 0U) ||
        ((Config->GateDriveHS & ~DRV8323_GATE_DRIVE_HS_DATA_MASK) != 0U) ||
        ((Config->GateDriveLS & ~DRV8323_GATE_DRIVE_LS_MASK) != 0U) ||
        ((Config->OCPControl & ~DRV8323_OCP_CONTROL_MASK) != 0U) ||
        ((Config->CSAControl & ~DRV8323_CSA_CONTROL_MASK) != 0U))
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    /*
     * Unlock first while preserving the active IDRIVE fields. This works
     * both after reset and when a previous configuration left LOCK = 110b.
     */
    status = DRV8323_ReadRegister(
        DRV8323_REG_GATE_DRIVE_HS,
        &currentGateDriveHS);
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_WriteRegister(
        DRV8323_REG_GATE_DRIVE_HS,
        (uint16_t)(DRV8323_HS_LOCK_UNLOCK |
                   (currentGateDriveHS & DRV8323_GATE_DRIVE_HS_DATA_MASK)),
        0);
    if (status != DRV8323_OK)
    {
        return status;
    }

    /* Configure the requested high-side source and sink currents. */
    gateDriveHS = (uint16_t)(DRV8323_HS_LOCK_UNLOCK |
                             Config->GateDriveHS);
    status = DRV8323_WriteAndVerify(
        DRV8323_REG_GATE_DRIVE_HS,
        gateDriveHS,
        DRV8323_SPI_DATA_MASK);
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_WriteAndVerify(
        DRV8323_REG_DRIVER_CONTROL,
        (uint16_t)(Config->DriverControl & ~DRV8323_CTRL_CLR_FLT),
        (uint16_t)(DRV8323_DRIVER_CONTROL_MASK & ~DRV8323_CTRL_CLR_FLT));
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_WriteAndVerify(
        DRV8323_REG_GATE_DRIVE_LS,
        Config->GateDriveLS,
        DRV8323_GATE_DRIVE_LS_MASK);
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_WriteAndVerify(
        DRV8323_REG_OCP_CONTROL,
        Config->OCPControl,
        DRV8323_OCP_CONTROL_MASK);
    if (status != DRV8323_OK)
    {
        return status;
    }

    status = DRV8323_WriteAndVerify(
        DRV8323_REG_CSA_CONTROL,
        Config->CSAControl,
        DRV8323_CSA_CONTROL_MASK);
    if (status != DRV8323_OK)
    {
        return status;
    }

    if (Config->LockAfterWrite != 0U)
    {
        gateDriveHS = (uint16_t)(DRV8323_HS_LOCK_LOCK |
                                 Config->GateDriveHS);
        status = DRV8323_WriteAndVerify(
            DRV8323_REG_GATE_DRIVE_HS,
            gateDriveHS,
            DRV8323_SPI_DATA_MASK);
    }

    return status;
}

DRV8323_StatusTypeDef DRV8323_ReadFaults(
    DRV8323_FaultTypeDef *Faults)
{
    DRV8323_StatusTypeDef status;

    if (Faults == 0)
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    status = DRV8323_ReadRegister(
        DRV8323_REG_FAULT_STATUS_1,
        &Faults->Status1);
    if (status != DRV8323_OK)
    {
        return status;
    }

    return DRV8323_ReadRegister(
        DRV8323_REG_FAULT_STATUS_2,
        &Faults->Status2);
}

DRV8323_StatusTypeDef DRV8323_SPICommunicationTest(
    DRV8323_SPITestResultTypeDef *Result)
{
    DRV8323_StatusTypeDef status;
    uint16_t gateDriveHS;
    uint16_t unlockValue;
    uint16_t original;
    uint16_t testValue;
    uint32_t index;

    if (Result == 0)
    {
        return DRV8323_INVALID_ARGUMENT;
    }

    Result->Status = DRV8323_ERROR;
    Result->FailedStep = DRV8323_SPI_TEST_STEP_INIT;
    Result->FaultPinActive = 0U;
    Result->GateDriveHSOriginal = 0U;
    Result->GateDriveHSUnlockValue = 0U;
    Result->GateDriveHSUnlockReadback = 0U;
    Result->DriverControlOriginal = 0U;
    Result->DriverControlTestValue = 0U;
    Result->DriverControlTestReadback = 0U;
    Result->DriverControlRestoreReadback = 0U;
    for (index = 0U; index < 7U; index++)
    {
        Result->Registers[index] = 0U;
    }

    /* Passing a null configuration leaves all control registers at reset. */
    status = DRV8323_Init(0);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    Result->FaultPinActive = DRV8323_IsFaultActive();
    Result->FailedStep = DRV8323_SPI_TEST_STEP_READ_BASE;
    for (index = 0U; index < 7U; index++)
    {
        status = DRV8323_ReadRegister(
            (DRV8323_RegisterTypeDef)index,
            &Result->Registers[index]);
        if (status != DRV8323_OK)
        {
            Result->Status = status;
            return status;
        }
    }

    /*
     * Do not assume the current LOCK state.  Preserve both IDRIVE fields and
     * explicitly write the 011b unlock key before testing another control
     * register.  The reset value of register 0x03 is normally 0x03FF.
     */
    gateDriveHS = Result->Registers[DRV8323_REG_GATE_DRIVE_HS];
    unlockValue = (uint16_t)(DRV8323_HS_LOCK_UNLOCK |
                             (gateDriveHS &
                              DRV8323_GATE_DRIVE_HS_DATA_MASK));
    Result->GateDriveHSOriginal = gateDriveHS;
    Result->GateDriveHSUnlockValue = unlockValue;

    Result->FailedStep = DRV8323_SPI_TEST_STEP_WRITE_UNLOCK;
    status = DRV8323_WriteRegister(
        DRV8323_REG_GATE_DRIVE_HS,
        unlockValue,
        0);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    Result->FailedStep = DRV8323_SPI_TEST_STEP_READ_UNLOCK;
    status = DRV8323_ReadRegister(
        DRV8323_REG_GATE_DRIVE_HS,
        &Result->GateDriveHSUnlockReadback);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    if (Result->GateDriveHSUnlockReadback != unlockValue)
    {
        Result->FailedStep = DRV8323_SPI_TEST_STEP_VERIFY_UNLOCK;
        Result->Status = DRV8323_VERIFY_ERROR;
        return DRV8323_VERIFY_ERROR;
    }

    original = Result->Registers[DRV8323_REG_DRIVER_CONTROL];
    original &= (uint16_t)~DRV8323_CTRL_CLR_FLT;
    testValue = (uint16_t)(original ^ DRV8323_CTRL_OTW_REP);
    Result->DriverControlOriginal = original;
    Result->DriverControlTestValue = testValue;

    Result->FailedStep = DRV8323_SPI_TEST_STEP_WRITE_TEST;
    status = DRV8323_WriteRegister(
        DRV8323_REG_DRIVER_CONTROL,
        testValue,
        0);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    Result->FailedStep = DRV8323_SPI_TEST_STEP_READ_TEST;
    status = DRV8323_ReadRegister(
        DRV8323_REG_DRIVER_CONTROL,
        &Result->DriverControlTestReadback);
    if (status != DRV8323_OK)
    {
        /* Best-effort restore after a completed test write. */
        (void)DRV8323_WriteRegister(
            DRV8323_REG_DRIVER_CONTROL,
            original,
            0);
        Result->Status = status;
        return status;
    }

    if (Result->DriverControlTestReadback != testValue)
    {
        /* The reporting bit is harmless, but do not leave it changed. */
        (void)DRV8323_WriteRegister(
            DRV8323_REG_DRIVER_CONTROL,
            original,
            0);
        Result->FailedStep = DRV8323_SPI_TEST_STEP_VERIFY_TEST;
        Result->Status = DRV8323_VERIFY_ERROR;
        return DRV8323_VERIFY_ERROR;
    }

    Result->FailedStep = DRV8323_SPI_TEST_STEP_RESTORE;
    status = DRV8323_WriteRegister(
        DRV8323_REG_DRIVER_CONTROL,
        original,
        0);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    Result->FailedStep = DRV8323_SPI_TEST_STEP_READ_RESTORE;
    status = DRV8323_ReadRegister(
        DRV8323_REG_DRIVER_CONTROL,
        &Result->DriverControlRestoreReadback);
    if (status != DRV8323_OK)
    {
        Result->Status = status;
        return status;
    }

    if (Result->DriverControlRestoreReadback != original)
    {
        Result->FailedStep = DRV8323_SPI_TEST_STEP_VERIFY_RESTORE;
        Result->Status = DRV8323_VERIFY_ERROR;
        return DRV8323_VERIFY_ERROR;
    }

    Result->FailedStep = DRV8323_SPI_TEST_STEP_NONE;
    Result->Status = DRV8323_OK;
    return DRV8323_OK;
}

DRV8323_StatusTypeDef DRV8323_ClearFaults(void)
{
    DRV8323_StatusTypeDef status;
    uint16_t driverControl;

    status = DRV8323_ReadRegister(
        DRV8323_REG_DRIVER_CONTROL,
        &driverControl);
    if (status != DRV8323_OK)
    {
        return status;
    }

    return DRV8323_WriteRegister(
        DRV8323_REG_DRIVER_CONTROL,
        (uint16_t)(driverControl | DRV8323_CTRL_CLR_FLT),
        0);
}

DRV8323_StatusTypeDef DRV8323_Enable(void)
{
    if (s_cyclesPerMicrosecond == 0UL)
    {
        return DRV8323_ERROR;
    }

    gpio_bit_set(DRV8323_ENABLE_GPIO, DRV8323_ENABLE_PIN);
    DRV8323_DelayUs(DRV8323_WAKE_DELAY_US);
    return DRV8323_OK;
}

void DRV8323_Disable(void)
{
    gpio_bit_reset(DRV8323_ENABLE_GPIO, DRV8323_ENABLE_PIN);
}

uint8_t DRV8323_IsFaultActive(void)
{
    if (gpio_input_bit_get(
            DRV8323_NFAULT_GPIO,
            DRV8323_NFAULT_PIN) == RESET)
    {
        return 1U;
    }
    return 0U;
}

void DRV8323_SetCalibrationPin(uint8_t Enable)
{
    if (Enable != 0U)
    {
        gpio_bit_set(DRV8323_CAL_GPIO, DRV8323_CAL_PIN);
    }
    else
    {
        gpio_bit_reset(DRV8323_CAL_GPIO, DRV8323_CAL_PIN);
    }
}

DRV8323_StatusTypeDef DRV8323_SetCSACalibration(uint8_t Enable)
{
    uint16_t value;

    value = (Enable != 0U) ? DRV8323_CSA_CAL_ALL : 0U;
    return DRV8323_UpdateRegister(
        DRV8323_REG_CSA_CONTROL,
        DRV8323_CSA_CAL_ALL,
        value);
}
