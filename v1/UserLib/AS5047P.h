/*************************************
 * @file           : AS5047P.h
 * @brief          : magnetic position sensor
 * @author         : Ouyang Junyuan
 *************************************/

#ifndef AS5047P_H_
#define AS5047P_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

#include "bsp_spi.h"

	/*
	 * 保留原结构体名称和字段名称。
	 *
	 * 仅将STM32 HAL类型替换成当前GD32 BSP类型：
	 *
	 * SPI_HandleTypeDef -> BSP_SPI_HandleTypeDef
	 * GPIO_TypeDef *    -> uint32_t
	 */
	typedef struct
	{
		BSP_SPI_HandleTypeDef *hspin;

		uint32_t CSNport;
		uint32_t CSNpin;
	} AS5047_TypeDef;

/*
 * SPI命令帧。
 *
 * bit15：偶校验位
 * bit14：读写位，1为读，0为写
 * bit13:0：寄存器地址
 */
#define AS5047_COMMAND_READ 0x4000U
#define AS5047_COMMAND_WRITE 0x0000U

#define AS5047_PARITY_BIT 0x8000U
#define AS5047_ERROR_BIT 0x4000U
#define AS5047_DATA_MASK 0x3FFFU
#define AS5047_COMMAND_MASK 0x7FFFU
#define AS5047_INVALID_DATA 0xFFFFU
#define AS5047_ANGLE_MAX_AGE_US 1000UL

	/* DMA角度健康状态，可在调试器中观察。1ms无有效采样则失效。 */
	extern volatile uint8_t AS5047_AngleValid;
	extern volatile uint32_t AS5047_AngleSequence;
	extern volatile uint32_t AS5047_ErrorCount;

/* Volatile registers */
#define NOP_AS5047P_VOL_REG_ADD 0x0000U
#define ERRFL_AS5047P_VOL_REG_ADD 0x0001U
#define PROG_AS5047P_VOL_REG_ADD 0x0003U
#define DIAAGC_AS5047P_VOL_REG_ADD 0x3FFCU
#define MAG_AS5047P_VOL_REG_ADD 0x3FFDU
#define ANGLEUNC_AS5047P_VOL_REG_ADD 0x3FFEU
#define ANGLECOM_AS5047P_VOL_REG_ADD 0x3FFFU

/* FOC统一使用DAEC补偿角度；零位寄存器设置仍读取ANGLEUNC。 */
#define AS5047_ANGLE_REGISTER ANGLECOM_AS5047P_VOL_REG_ADD

/* Non-volatile registers */
#define ZPOSM_AS5047P_nVOL_REG_ADD 0x0016U
#define ZPOSL_AS5047P_nVOL_REG_ADD 0x0017U
#define SETTINGS1_AS5047P_nVOL_REG_ADD 0x0018U
#define SETTINGS2_AS5047P_nVOL_REG_ADD 0x0019U
#define RED_AS5047P_VOL_nREG_ADD 0x001AU

	/*
	 * 初始化AS5047P使用的SPI和CS。
	 */
	void AS5047_Init(void);

	/*
	 * 保留原辅助函数名称。
	 */
	void error_inf_loop(void);

	uint16_t Parity_bit_Calculate(
		uint16_t data_2_cal);

	uint16_t SPI_ReadWrite_OneByte(
		int devidx,
		uint16_t _txdata);

	/*
	 * AS5047P寄存器读写。
	 * 阻塞访问；DMA正在占用SPI或帧校验失败时返回AS5047_INVALID_DATA。
	 * 多寄存器设置（例如置零）应在停止控制后进行。
	 */
	uint16_t AS5047_WriteData(
		int devidx,
		uint16_t addr,
		uint16_t data);

	uint16_t AS5047_ReadData(
		int devidx,
		uint16_t addr);

	/*
	 * 获取DAEC补偿后的机械角度（ANGLECOM），单位为弧度。
	 * 主循环调用：总线空闲时同步读取，适用于启动校准；忙时保留旧值。
	 * 中断调用：返回最近有效角度并启动下一次DMA读取，不等待SPI。
	 * 20kHz调用时通常使用上一个周期的采样，约有一个周期延迟。
	 * AS5047_AngleValid为0时，调用者不能继续使用该角度闭环驱动。
	 * SPI硬件故障会锁存为ERROR，停止控制后调用AS5047_Init恢复。
	 */
	float AS5047_GetAngleF(
		int devidx);

	/* SPI0_RX DMA入口，已在AS5047P.c定义，不要重复定义。 */
	void DMA0_Channel1_IRQHandler(void);

	/*
	 * 将当前位置写入零位寄存器。
	 *
	 * 这里只修改寄存器，不执行OTP烧录。
	 */
	void AS5047_SetZeroPosition(
		int devidx);

	uint16_t AS5047_Get_ZeroPosition(
		int devidx);

	uint16_t AS5047_Get_ERRFL(
		int devidx);

	/*
	 * 保留原有诊断函数名称。
	 */
	void AS5047_Diagnostics(void);

	uint16_t AS5047D_Get_MAGCORDIC_Value(
		int devidx);

	unsigned int AS5047P_Get_AGC_Value(
		int devidx);

#ifdef __cplusplus
}
#endif

#endif /* AS5047P_H_ */
