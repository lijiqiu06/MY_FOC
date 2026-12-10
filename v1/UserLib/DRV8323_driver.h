/*************************************
 * @file           : DRV8323_driver.h
 * @brief          : DRV8323RS SPI gate-driver interface
 *************************************/

#ifndef DRV8323_DRIVER_H_
#define DRV8323_DRIVER_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

/*
 * Board connections from the current schematic:
 *
 *   PA5  -> SCLK       PA11 -> CAL
 *   PA6  -> SDO/MISO   PA12 -> ENABLE
 *   PA7  -> SDI/MOSI   PB7  -> nFAULT
 *   PB0  -> nSCS
 *
 * SPI0 is shared with the AS5047P, which uses the remapped PB3/PB4/PB5
 * pins. The implementation temporarily selects the default PA5/PA6/PA7
 * mapping for one DRV8323 frame, then restores the previous mapping.
 */

#define DRV8323_SPI_READ                 0x8000U
#define DRV8323_SPI_WRITE                0x0000U
#define DRV8323_SPI_ADDRESS_SHIFT        11U
#define DRV8323_SPI_ADDRESS_MASK         0x7800U
#define DRV8323_SPI_DATA_MASK            0x07FFU

typedef enum
{
    DRV8323_REG_FAULT_STATUS_1 = 0x00U,
    DRV8323_REG_FAULT_STATUS_2 = 0x01U,
    DRV8323_REG_DRIVER_CONTROL = 0x02U,
    DRV8323_REG_GATE_DRIVE_HS  = 0x03U,
    DRV8323_REG_GATE_DRIVE_LS  = 0x04U,
    DRV8323_REG_OCP_CONTROL    = 0x05U,
    DRV8323_REG_CSA_CONTROL    = 0x06U
} DRV8323_RegisterTypeDef;

typedef enum
{
    DRV8323_OK = 0U,
    DRV8323_ERROR,
    DRV8323_BUSY,
    DRV8323_TIMEOUT,
    DRV8323_INVALID_ARGUMENT,
    DRV8323_VERIFY_ERROR
} DRV8323_StatusTypeDef;

/* Fault Status 1 (address 0x00). */
#define DRV8323_FAULT1_FAULT             (1U << 10U)
#define DRV8323_FAULT1_VDS_OCP           (1U << 9U)
#define DRV8323_FAULT1_GDF               (1U << 8U)
#define DRV8323_FAULT1_UVLO              (1U << 7U)
#define DRV8323_FAULT1_OTSD              (1U << 6U)
#define DRV8323_FAULT1_VDS_HA            (1U << 5U)
#define DRV8323_FAULT1_VDS_LA            (1U << 4U)
#define DRV8323_FAULT1_VDS_HB            (1U << 3U)
#define DRV8323_FAULT1_VDS_LB            (1U << 2U)
#define DRV8323_FAULT1_VDS_HC            (1U << 1U)
#define DRV8323_FAULT1_VDS_LC            (1U << 0U)

/* Fault Status 2 (address 0x01). */
#define DRV8323_FAULT2_SA_OC             (1U << 10U)
#define DRV8323_FAULT2_SB_OC             (1U << 9U)
#define DRV8323_FAULT2_SC_OC             (1U << 8U)
#define DRV8323_FAULT2_OTW               (1U << 7U)
#define DRV8323_FAULT2_CPUV              (1U << 6U)
#define DRV8323_FAULT2_VGS_HA            (1U << 5U)
#define DRV8323_FAULT2_VGS_LA            (1U << 4U)
#define DRV8323_FAULT2_VGS_HB            (1U << 3U)
#define DRV8323_FAULT2_VGS_LB            (1U << 2U)
#define DRV8323_FAULT2_VGS_HC            (1U << 1U)
#define DRV8323_FAULT2_VGS_LC            (1U << 0U)

/* Driver Control (address 0x02). */
#define DRV8323_CTRL_DIS_CPUV             (1U << 9U)
#define DRV8323_CTRL_DIS_GDF              (1U << 8U)
#define DRV8323_CTRL_OTW_REP              (1U << 7U)
#define DRV8323_CTRL_PWM_MODE_SHIFT       5U
#define DRV8323_CTRL_PWM_MODE_MASK        (3U << DRV8323_CTRL_PWM_MODE_SHIFT)
#define DRV8323_CTRL_PWM_MODE_6X          (0U << DRV8323_CTRL_PWM_MODE_SHIFT)
#define DRV8323_CTRL_PWM_MODE_3X          (1U << DRV8323_CTRL_PWM_MODE_SHIFT)
#define DRV8323_CTRL_PWM_MODE_1X          (2U << DRV8323_CTRL_PWM_MODE_SHIFT)
#define DRV8323_CTRL_PWM_MODE_INDEPENDENT (3U << DRV8323_CTRL_PWM_MODE_SHIFT)
#define DRV8323_CTRL_1PWM_COM             (1U << 4U)
#define DRV8323_CTRL_1PWM_DIR             (1U << 3U)
#define DRV8323_CTRL_COAST                (1U << 2U)
#define DRV8323_CTRL_BRAKE                (1U << 1U)
#define DRV8323_CTRL_CLR_FLT              (1U << 0U)

/* Gate Drive HS (address 0x03). */
#define DRV8323_HS_LOCK_SHIFT             8U
#define DRV8323_HS_LOCK_MASK              (7U << DRV8323_HS_LOCK_SHIFT)
#define DRV8323_HS_LOCK_UNLOCK            (3U << DRV8323_HS_LOCK_SHIFT)
#define DRV8323_HS_LOCK_LOCK              (6U << DRV8323_HS_LOCK_SHIFT)
#define DRV8323_HS_IDRIVEP_SHIFT          4U
#define DRV8323_HS_IDRIVEP_MASK           (15U << DRV8323_HS_IDRIVEP_SHIFT)
#define DRV8323_HS_IDRIVEN_SHIFT          0U
#define DRV8323_HS_IDRIVEN_MASK           (15U << DRV8323_HS_IDRIVEN_SHIFT)
#define DRV8323_HS_IDRIVEP(value)         \
    ((((uint16_t)(value)) & 0x0FU) << DRV8323_HS_IDRIVEP_SHIFT)
#define DRV8323_HS_IDRIVEN(value)         \
    ((((uint16_t)(value)) & 0x0FU) << DRV8323_HS_IDRIVEN_SHIFT)

/* Gate Drive LS (address 0x04). */
#define DRV8323_LS_CBC                    (1U << 10U)
#define DRV8323_LS_TDRIVE_SHIFT           8U
#define DRV8323_LS_TDRIVE_MASK            (3U << DRV8323_LS_TDRIVE_SHIFT)
#define DRV8323_LS_TDRIVE_500_NS          (0U << DRV8323_LS_TDRIVE_SHIFT)
#define DRV8323_LS_TDRIVE_1000_NS         (1U << DRV8323_LS_TDRIVE_SHIFT)
#define DRV8323_LS_TDRIVE_2000_NS         (2U << DRV8323_LS_TDRIVE_SHIFT)
#define DRV8323_LS_TDRIVE_4000_NS         (3U << DRV8323_LS_TDRIVE_SHIFT)
#define DRV8323_LS_IDRIVEP_SHIFT          4U
#define DRV8323_LS_IDRIVEP_MASK           (15U << DRV8323_LS_IDRIVEP_SHIFT)
#define DRV8323_LS_IDRIVEN_SHIFT          0U
#define DRV8323_LS_IDRIVEN_MASK           (15U << DRV8323_LS_IDRIVEN_SHIFT)
#define DRV8323_LS_IDRIVEP(value)         \
    ((((uint16_t)(value)) & 0x0FU) << DRV8323_LS_IDRIVEP_SHIFT)
#define DRV8323_LS_IDRIVEN(value)         \
    ((((uint16_t)(value)) & 0x0FU) << DRV8323_LS_IDRIVEN_SHIFT)

/* OCP Control (address 0x05). */
#define DRV8323_OCP_TRETRY_4_MS           (0U << 10U)
#define DRV8323_OCP_TRETRY_50_US          (1U << 10U)
#define DRV8323_OCP_DEAD_TIME_SHIFT       8U
#define DRV8323_OCP_DEAD_TIME_MASK        (3U << DRV8323_OCP_DEAD_TIME_SHIFT)
#define DRV8323_OCP_DEAD_TIME_50_NS       (0U << DRV8323_OCP_DEAD_TIME_SHIFT)
#define DRV8323_OCP_DEAD_TIME_100_NS      (1U << DRV8323_OCP_DEAD_TIME_SHIFT)
#define DRV8323_OCP_DEAD_TIME_200_NS      (2U << DRV8323_OCP_DEAD_TIME_SHIFT)
#define DRV8323_OCP_DEAD_TIME_400_NS      (3U << DRV8323_OCP_DEAD_TIME_SHIFT)
#define DRV8323_OCP_MODE_SHIFT            6U
#define DRV8323_OCP_MODE_MASK             (3U << DRV8323_OCP_MODE_SHIFT)
#define DRV8323_OCP_MODE_LATCHED          (0U << DRV8323_OCP_MODE_SHIFT)
#define DRV8323_OCP_MODE_RETRY            (1U << DRV8323_OCP_MODE_SHIFT)
#define DRV8323_OCP_MODE_REPORT_ONLY      (2U << DRV8323_OCP_MODE_SHIFT)
#define DRV8323_OCP_MODE_DISABLED         (3U << DRV8323_OCP_MODE_SHIFT)
#define DRV8323_OCP_DEGLITCH_SHIFT        4U
#define DRV8323_OCP_DEGLITCH_MASK         (3U << DRV8323_OCP_DEGLITCH_SHIFT)
#define DRV8323_OCP_DEGLITCH_2_US         (0U << DRV8323_OCP_DEGLITCH_SHIFT)
#define DRV8323_OCP_DEGLITCH_4_US         (1U << DRV8323_OCP_DEGLITCH_SHIFT)
#define DRV8323_OCP_DEGLITCH_6_US         (2U << DRV8323_OCP_DEGLITCH_SHIFT)
#define DRV8323_OCP_DEGLITCH_8_US         (3U << DRV8323_OCP_DEGLITCH_SHIFT)
#define DRV8323_OCP_VDS_LEVEL_MASK        0x000FU
#define DRV8323_OCP_VDS_LEVEL(value)      (((uint16_t)(value)) & 0x000FU)

/* CSA Control (address 0x06). */
#define DRV8323_CSA_FET                   (1U << 10U)
#define DRV8323_CSA_VREF_DIV              (1U << 9U)
#define DRV8323_CSA_LS_REF                (1U << 8U)
#define DRV8323_CSA_GAIN_SHIFT            6U
#define DRV8323_CSA_GAIN_MASK             (3U << DRV8323_CSA_GAIN_SHIFT)
#define DRV8323_CSA_GAIN_5_V_V            (0U << DRV8323_CSA_GAIN_SHIFT)
#define DRV8323_CSA_GAIN_10_V_V           (1U << DRV8323_CSA_GAIN_SHIFT)
#define DRV8323_CSA_GAIN_20_V_V           (2U << DRV8323_CSA_GAIN_SHIFT)
#define DRV8323_CSA_GAIN_40_V_V           (3U << DRV8323_CSA_GAIN_SHIFT)
#define DRV8323_CSA_DIS_SEN               (1U << 5U)
#define DRV8323_CSA_CAL_A                 (1U << 4U)
#define DRV8323_CSA_CAL_B                 (1U << 3U)
#define DRV8323_CSA_CAL_C                 (1U << 2U)
#define DRV8323_CSA_CAL_ALL               \
    (DRV8323_CSA_CAL_A | DRV8323_CSA_CAL_B | DRV8323_CSA_CAL_C)
#define DRV8323_CSA_SEN_LVL_SHIFT         0U
#define DRV8323_CSA_SEN_LVL_MASK          (3U << DRV8323_CSA_SEN_LVL_SHIFT)
#define DRV8323_CSA_SEN_LVL_0_25_V        (0U << DRV8323_CSA_SEN_LVL_SHIFT)
#define DRV8323_CSA_SEN_LVL_0_50_V        (1U << DRV8323_CSA_SEN_LVL_SHIFT)
#define DRV8323_CSA_SEN_LVL_0_75_V        (2U << DRV8323_CSA_SEN_LVL_SHIFT)
#define DRV8323_CSA_SEN_LVL_1_00_V        (3U << DRV8323_CSA_SEN_LVL_SHIFT)

/* Datasheet reset values. GateDriveHS contains only the two IDRIVE fields. */
#define DRV8323_RESET_DRIVER_CONTROL      0x0000U
#define DRV8323_RESET_GATE_DRIVE_HS       0x00FFU
#define DRV8323_RESET_GATE_DRIVE_LS       0x07FFU
#define DRV8323_RESET_OCP_CONTROL         0x0159U
#define DRV8323_RESET_CSA_CONTROL         0x0283U

typedef struct
{
    uint16_t DriverControl;
    uint16_t GateDriveHS;
    uint16_t GateDriveLS;
    uint16_t OCPControl;
    uint16_t CSAControl;
    uint8_t LockAfterWrite;
} DRV8323_ConfigTypeDef;

typedef struct
{
    uint16_t Status1;
    uint16_t Status2;
} DRV8323_FaultTypeDef;

/*
 * Result snapshot produced by DRV8323_SPICommunicationTest().
 *
 * Registers[] contains addresses 0x00 through 0x06 in that order.  The
 * function toggles only OTW_REP in DRIVER_CONTROL, verifies the new value,
 * then restores and verifies the original register value.
 */
typedef struct
{
    DRV8323_StatusTypeDef Status;
    uint16_t Registers[7];
    uint16_t GateDriveHSOriginal;
    uint16_t GateDriveHSUnlockValue;
    uint16_t GateDriveHSUnlockReadback;
    uint16_t DriverControlOriginal;
    uint16_t DriverControlTestValue;
    uint16_t DriverControlTestReadback;
    uint16_t DriverControlRestoreReadback;
    uint8_t FailedStep;
    uint8_t FaultPinActive;
} DRV8323_SPITestResultTypeDef;

#define DRV8323_SPI_TEST_STEP_NONE           0U
#define DRV8323_SPI_TEST_STEP_INIT           1U
#define DRV8323_SPI_TEST_STEP_READ_BASE      2U
#define DRV8323_SPI_TEST_STEP_WRITE_UNLOCK   3U
#define DRV8323_SPI_TEST_STEP_READ_UNLOCK    4U
#define DRV8323_SPI_TEST_STEP_VERIFY_UNLOCK  5U
#define DRV8323_SPI_TEST_STEP_WRITE_TEST     6U
#define DRV8323_SPI_TEST_STEP_READ_TEST      7U
#define DRV8323_SPI_TEST_STEP_VERIFY_TEST    8U
#define DRV8323_SPI_TEST_STEP_RESTORE        9U
#define DRV8323_SPI_TEST_STEP_READ_RESTORE   10U
#define DRV8323_SPI_TEST_STEP_VERIFY_RESTORE 11U

/*
 * Configure board GPIO/SPI, wake the device, and optionally apply Config.
 * The caller must keep all PWM inputs inactive until this function returns.
 */
DRV8323_StatusTypeDef DRV8323_Init(
    const DRV8323_ConfigTypeDef *Config);

/* Fill Config with the DRV8323RS power-on/reset values. */
void DRV8323_GetDefaultConfig(
    DRV8323_ConfigTypeDef *Config);

/* Apply all five control registers and verify each write by reading it back. */
DRV8323_StatusTypeDef DRV8323_ApplyConfig(
    const DRV8323_ConfigTypeDef *Config);

DRV8323_StatusTypeDef DRV8323_ReadRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t *Data);

/* PreviousData may be null; otherwise it receives the old register value. */
DRV8323_StatusTypeDef DRV8323_WriteRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t Data,
    uint16_t *PreviousData);

DRV8323_StatusTypeDef DRV8323_UpdateRegister(
    DRV8323_RegisterTypeDef Register,
    uint16_t Mask,
    uint16_t Value);

DRV8323_StatusTypeDef DRV8323_ReadFaults(
    DRV8323_FaultTypeDef *Faults);

/*
 * Perform a non-switching SPI read/write/readback test.
 *
 * The caller must keep all six PWM inputs inactive.  This function wakes the
 * DRV8323, reads every register, explicitly writes and verifies the register
 * unlock key, toggles the harmless OTW_REP reporting bit, verifies it, and
 * restores the original DRIVER_CONTROL value.  A named global result object
 * is convenient when inspecting the result in a debugger Watch window.
 */
DRV8323_StatusTypeDef DRV8323_SPICommunicationTest(
    DRV8323_SPITestResultTypeDef *Result);

DRV8323_StatusTypeDef DRV8323_ClearFaults(void);

/* ENABLE high wakes the device; this function waits the required 1 ms. */
DRV8323_StatusTypeDef DRV8323_Enable(void);

/* ENABLE low places the device in sleep and resets its SPI registers. */
void DRV8323_Disable(void);

/* Return 1 when the active-low nFAULT input is asserted, otherwise 0. */
uint8_t DRV8323_IsFaultActive(void);

/* Direct control of the external CAL pin shown in the schematic. */
void DRV8323_SetCalibrationPin(uint8_t Enable);

/* Control all three SPI CSA_CAL bits while preserving other CSA settings. */
DRV8323_StatusTypeDef DRV8323_SetCSACalibration(uint8_t Enable);

#ifdef __cplusplus
}
#endif

#endif /* DRV8323_DRIVER_H_ */
