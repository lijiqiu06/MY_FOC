#include "AS5047P.h"

#include "MOTORCONFIG.h"

#include "gd32f30x_gpio.h"
#include "gd32f30x_dma.h"
#include "gd32f30x_misc.h"
#include "gd32f30x_rcu.h"

/*
 * 当前工程只连接一个AS5047P：
 *
 * SPI：SPI0
 * SCK：PB3
 * MISO：PB4
 * MOSI：PB5
 * CS：PA15，软件控制，低电平有效
 */
AS5047_TypeDef Devs[] =
	{
		{&hspi0,
		 BSP_SPI_CS_GPIO,
		 BSP_SPI_CS_PIN}};

#define AS5047_DEVICE_COUNT \
	((uint32_t)(sizeof(Devs) / sizeof(Devs[0])))

/*
 * AS5047P要求：
 *
 * CS拉低到第一个时钟上升沿至少350ns；
 * 两次SPI帧之间CS高电平至少350ns。
 *
 * 使用DWT计数器保证至少500ns，不再使用64次软件循环。
 */
#define AS5047_DMA_IDLE 0U
#define AS5047_DMA_COMMAND 1U
#define AS5047_DMA_RESPONSE 2U
#define AS5047_DMA_CLEAR_ERROR 3U

static volatile uint16_t s_dmaRx;
static volatile uint16_t s_angleRaw;
static uint16_t s_angleCommand;
static volatile uint8_t s_busOwned;
static volatile uint8_t s_dmaPhase;
static volatile uint8_t s_clearError;
static uint32_t s_csCycles;
static uint32_t s_endCycles;
static volatile uint32_t s_sampleCycle;
static volatile uint32_t s_requestCycle;

volatile uint8_t AS5047_AngleValid;
volatile uint32_t AS5047_AngleSequence;
volatile uint32_t AS5047_ErrorCount;

static void AS5047_DMAStartFrame(uint16_t command);
static uint16_t AS5047_TransferFrame(int devidx, uint16_t data);

/*
 * 修复原代码中的设备下标判断：
 *
 * 原代码使用：
 *   devidx < 0 && devidx > count
 *
 * 两个条件不可能同时成立，应使用逻辑或。
 */
#define assert_idx(__devidx)         \
	do                               \
	{                                \
		if (((__devidx) < 0) ||      \
			((uint32_t)(__devidx) >= \
			 AS5047_DEVICE_COUNT))   \
		{                            \
			error_inf_loop();        \
		}                            \
	} while (0)

/*
 * 软件片选控制。
 *
 * 保留原宏名称。
 */
#define CS_1(__devidx)            \
	gpio_bit_set(                 \
		Devs[(__devidx)].CSNport, \
		Devs[(__devidx)].CSNpin)

#define CS_0(__devidx)            \
	gpio_bit_reset(               \
		Devs[(__devidx)].CSNport, \
		Devs[(__devidx)].CSNpin)

/*
 * CS时序延时。
 */
static void AS5047_CS_Delay(void)
{

	uint32_t start = DWT->CYCCNT;
	while ((uint32_t)(DWT->CYCCNT - start) < s_csCycles)
	{
	}
}

/* 保护整个多帧事务，不能让DMA角度读取插入寄存器读写之间。 */
static uint8_t AS5047_TryLock(void)
{
	uint32_t primask = __get_PRIMASK();
	uint8_t acquired = 0U;
	__disable_irq();
	if ((s_busOwned == 0U) && (hspi0.State == BSP_SPI_STATE_READY))
	{
		s_busOwned = 1U;
		acquired = 1U;
	}
	__set_PRIMASK(primask);
	return acquired;
}

static void AS5047_Unlock(void)
{
	__DMB();
	s_busOwned = 0U;
}

/* 完整16位返回帧必须通过偶校验，并且EF为0。 */
static uint8_t AS5047_FrameValid(uint16_t frame)
{
	return ((frame & AS5047_ERROR_BIT) == 0U) &&
		   (Parity_bit_Calculate(frame) == 0U);
}

static void AS5047_PublishAngle(uint16_t frame, uint32_t sampleCycle)
{
	s_angleRaw = frame & AS5047_DATA_MASK;
	s_sampleCycle = sampleCycle;
	AS5047_AngleSequence++;
	__DMB();
	AS5047_AngleValid = 1U;
}

/* 单帧只有16位，CPU写一次DATA即可；接收由DMA0 CH1完成。 */
static void AS5047_DMAStartFrame(uint16_t command)
{
	dma_channel_disable(DMA0, DMA_CH1);
	dma_flag_clear(DMA0, DMA_CH1, DMA_FLAG_G);
	dma_transfer_number_config(DMA0, DMA_CH1, 1U);
	CS_0(0);
	AS5047_CS_Delay();
	dma_channel_enable(DMA0, DMA_CH1);
	spi_dma_enable(SPI0, SPI_DMA_RECEIVE);
	SPI_DATA(SPI0) = command;
}

/* 硬件传输错误锁存，需要停止控制后调用AS5047_Init恢复。 */
static void AS5047_DMAFault(void)
{
	spi_dma_disable(SPI0, SPI_DMA_RECEIVE);
	dma_channel_disable(DMA0, DMA_CH1);
	dma_flag_clear(DMA0, DMA_CH1, DMA_FLAG_G);
	spi_disable(SPI0);
	CS_1(0);
	s_dmaPhase = AS5047_DMA_IDLE;
	AS5047_AngleValid = 0U;
	AS5047_ErrorCount++;
	hspi0.State = BSP_SPI_STATE_ERROR;
	AS5047_Unlock();
}

void DMA0_Channel1_IRQHandler(void)
{
	uint16_t frame;
	uint32_t start;

	if (dma_interrupt_flag_get(DMA0, DMA_CH1, DMA_INT_FLAG_ERR) == SET)
	{
		AS5047_DMAFault();
		return;
	}
	if (dma_interrupt_flag_get(DMA0, DMA_CH1, DMA_INT_FLAG_FTF) == RESET)
	{
		return;
	}
	spi_dma_disable(SPI0, SPI_DMA_RECEIVE);
	dma_channel_disable(DMA0, DMA_CH1);
	dma_flag_clear(DMA0, DMA_CH1, DMA_FLAG_G);
	__DMB();
	frame = s_dmaRx;

	/* RX DMA完成不直接等同于SCK停止；最多等待5us。 */
	start = DWT->CYCCNT;
	while ((SPI_STAT(SPI0) & SPI_STAT_TRANS) != 0U)
	{
		if ((uint32_t)(DWT->CYCCNT - start) >= SystemCoreClock / 200000UL)
		{
			AS5047_DMAFault();
			return;
		}
	}
	if ((SPI_STAT(SPI0) & (SPI_STAT_CONFERR | SPI_STAT_RXORERR)) != 0U)
	{
		AS5047_DMAFault();
		return;
	}
	/* 最后一个SCK下降沿到CS上升沿，保留至少100ns。 */
	start = DWT->CYCCNT;
	while ((uint32_t)(DWT->CYCCNT - start) < s_endCycles)
	{
	}
	CS_1(0);
	AS5047_CS_Delay();

	if (s_dmaPhase == AS5047_DMA_CLEAR_ERROR)
	{
		s_clearError = 0U;
		s_dmaPhase = AS5047_DMA_COMMAND;
		/* 命令在初始化时统一生成，包含读位和偶校验位。 */
		AS5047_DMAStartFrame(s_angleCommand);
	}
	else if (s_dmaPhase == AS5047_DMA_COMMAND)
	{
		s_dmaPhase = AS5047_DMA_RESPONSE;
		AS5047_DMAStartFrame(NOP_AS5047P_VOL_REG_ADD);
	}
	else if (s_dmaPhase == AS5047_DMA_RESPONSE)
	{
		if (AS5047_FrameValid(frame) != 0U)
		{
			AS5047_PublishAngle(frame, s_requestCycle);
		}
		else
		{
			/* 不用损坏的返回值覆盖角度，下次先读ERRFL清错。 */
			AS5047_ErrorCount++;
			s_clearError = 1U;
		}
		s_dmaPhase = AS5047_DMA_IDLE;
		hspi0.State = BSP_SPI_STATE_READY;
		AS5047_Unlock();
	}
	else
	{
		AS5047_DMAFault();
	}
}

/*
 * 生成带偶校验的16位命令帧。
 */
static uint16_t AS5047_MakeCommand(
	uint16_t addr,
	uint16_t readWrite)
{
	uint16_t command;

	command =
		(addr & AS5047_DATA_MASK) |
		(readWrite & AS5047_COMMAND_READ);

	/*
	 * Parity_bit_Calculate()返回低15位中1的奇偶性。
	 *
	 * 如果低15位中1的数量为奇数，则将bit15置1，
	 * 使完整16位帧中1的数量为偶数。
	 */
	if (Parity_bit_Calculate(
			command & AS5047_COMMAND_MASK) != 0U)
	{
		command |= AS5047_PARITY_BIT;
	}

	return command;
}

/*
 * 生成带偶校验的写数据帧。
 */
static uint16_t AS5047_MakeDataFrame(
	uint16_t data)
{
	uint16_t frame;

	frame = data & AS5047_DATA_MASK;

	if (Parity_bit_Calculate(frame) != 0U)
	{
		frame |= AS5047_PARITY_BIT;
	}

	return frame;
}

/*
 * 致命错误处理。
 *
 * 保留原函数名称。
 */
void error_inf_loop(void)
{
	while (1)
	{
	}
}

/*
 * 计算数据中1的奇偶性。
 *
 * 返回：
 *   0：1的数量为偶数
 *   1：1的数量为奇数
 */
uint16_t Parity_bit_Calculate(
	uint16_t data_2_cal)
{
	data_2_cal ^= data_2_cal >> 8U;
	data_2_cal ^= data_2_cal >> 4U;
	data_2_cal ^= data_2_cal >> 2U;
	data_2_cal ^= data_2_cal >> 1U;
	return data_2_cal & 0x0001U;
}

/*
 * 完成一次16位SPI传输。
 *
 * 每次调用对应一个完整的AS5047P SPI帧：
 *
 *   CS拉低
 *   等待tL
 *   发送并接收16位
 *   CS拉高
 *   等待tCSn
 */
uint16_t SPI_ReadWrite_OneByte(
	int devidx,
	uint16_t _txdata)
{
	uint16_t data;
	assert_idx(devidx);
	if (AS5047_TryLock() == 0U)
	{
		return AS5047_INVALID_DATA;
	}
	data = AS5047_TransferFrame(devidx, _txdata);
	AS5047_Unlock();
	return data;
}

/* 调用者必须持有总线锁；仅初始化/低频寄存器访问使用。 */
static uint16_t AS5047_TransferFrame(
	int devidx,
	uint16_t _txdata)
{
	BSP_SPI_StatusTypeDef status;
	uint16_t rxdata;

	assert_idx(devidx);

	rxdata = 0U;

	CS_0(devidx);
	AS5047_CS_Delay();

	status = BSP_SPI_TransmitReceive16(
		Devs[devidx].hspin,
		_txdata,
		&rxdata,
		BSP_SPI_TIMEOUT_DEFAULT);

	CS_1(devidx);
	AS5047_CS_Delay();

	if (status != BSP_SPI_OK)
	{
		/*
		 * 使用超出14位范围的返回值，不能把失败误认为零角度。
		 */
		rxdata = AS5047_INVALID_DATA;
		AS5047_ErrorCount++;
	}

	return rxdata;
}

/*
 * 写AS5047P寄存器。
 *
 * 写操作包含两个独立的16位SPI帧：
 *
 *   第1帧：写命令和寄存器地址
 *   第2帧：写入的数据
 */
uint16_t AS5047_WriteData(
	int devidx,
	uint16_t addr,
	uint16_t data)
{
	uint16_t command;
	uint16_t dataFrame;
	uint16_t feedback;

	assert_idx(devidx);

	if (AS5047_TryLock() == 0U)
	{
		return AS5047_INVALID_DATA;
	}

	command = AS5047_MakeCommand(
		addr,
		AS5047_COMMAND_WRITE);

	dataFrame = AS5047_MakeDataFrame(data);

	/*
	 * 第一个返回帧是上一次SPI命令的结果，
	 * 当前接口保持原行为，将其丢弃。
	 */
	(void)AS5047_TransferFrame(
		devidx,
		command);

	/*
	 * 返回发送数据帧时接收到的反馈。
	 * 保持原函数返回值行为，不去掉PAR和EF位。
	 */
	feedback = AS5047_TransferFrame(
		devidx,
		dataFrame);

	AS5047_Unlock();
	return feedback;
}

/*
 * 读AS5047P寄存器。
 *
 * AS5047P采用流水线读取：
 *
 *   第1帧发送读命令；
 *   第2帧发送NOP，同时接收第1帧请求的数据。
 */
uint16_t AS5047_ReadData(
	int devidx,
	uint16_t addr)
{
	uint16_t command;
	uint16_t data;
	uint32_t sampleCycle;

	assert_idx(devidx);
	if (AS5047_TryLock() == 0U)
	{
		return AS5047_INVALID_DATA;
	}
	sampleCycle = DWT->CYCCNT;

	command = AS5047_MakeCommand(
		addr,
		AS5047_COMMAND_READ);

	(void)AS5047_TransferFrame(
		devidx,
		command);

	data = AS5047_TransferFrame(
		devidx,
		NOP_AS5047P_VOL_REG_ADD);

	/*
	 * bit15为数据偶校验位；
	 * bit14为错误标志；
	 * bit13:0为寄存器数据。
	 */
	if ((hspi0.State != BSP_SPI_STATE_READY) ||
		(AS5047_FrameValid(data) == 0U))
	{
		AS5047_ErrorCount++;
		s_clearError = 1U;
		data = AS5047_INVALID_DATA;
	}
	else
	{
		if (addr == AS5047_ANGLE_REGISTER)
		{
			AS5047_PublishAngle(data, sampleCycle);
		}
		data &= AS5047_DATA_MASK;
	}
	AS5047_Unlock();
	return data;
}

/*
 * 返回DAEC补偿后的机械角度，单位为弧度。
 * DAEC补偿芯片内部动态延迟，不补偿MCU侧DMA缓存的等待时间。
 *
 * 保持原工程的旋转方向：
 *
 *   angle = 2PI - raw * 2PI / 16384
 */
float AS5047_GetAngleF(
	int devidx)
{
	uint16_t angle_raw;

	assert_idx(devidx);

	/* 主循环的校准/零位读取保持同步语义，避免读到启动时的旧角度。 */
	if (__get_IPSR() == 0U)
	{
		(void)AS5047_ReadData(devidx, AS5047_ANGLE_REGISTER);
	}

	/* 1ms没有有效更新则失效；不在高优先级电流环中强拆DMA事务。 */
	if ((uint32_t)(DWT->CYCCNT - s_sampleCycle) >=
		(SystemCoreClock / 1000000UL) * AS5047_ANGLE_MAX_AGE_US)
	{
		AS5047_AngleValid = 0U;
	}
	angle_raw = s_angleRaw;

	if ((__get_IPSR() != 0U) && (AS5047_TryLock() != 0U))
	{
		hspi0.State = BSP_SPI_STATE_BUSY_TX_RX;
		s_requestCycle = DWT->CYCCNT;
		if (s_clearError != 0U)
		{
			s_dmaPhase = AS5047_DMA_CLEAR_ERROR;
			AS5047_DMAStartFrame(0x4001U); /* 读ERRFL，偶校验 */
		}
		else
		{
			s_dmaPhase = AS5047_DMA_COMMAND;
			AS5047_DMAStartFrame(s_angleCommand);
		}
	}

	return _2PI -
		   ((float)angle_raw * 0.0003834951969714103f);
}

/*
 * 初始化AS5047P使用的SPI。
 */
void AS5047_Init(void)
{
	uint32_t index;
	dma_parameter_struct dmaInit;

	/* 只在启动或停止控制后初始化；不清零全局DWT计数器。 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	s_csCycles = (SystemCoreClock + 1999999UL) / 2000000UL;
	s_endCycles = (SystemCoreClock + 9999999UL) / 10000000UL;
	s_busOwned = 0U;
	s_dmaPhase = AS5047_DMA_IDLE;
	s_clearError = 0U;
	s_angleRaw = 0U;
	s_angleCommand = AS5047_MakeCommand(AS5047_ANGLE_REGISTER, AS5047_COMMAND_READ);
	AS5047_AngleValid = 0U;
	AS5047_AngleSequence = 0UL;
	AS5047_ErrorCount = 0UL;

	rcu_periph_clock_enable(RCU_DMA0);
	NVIC_DisableIRQ(DMA0_Channel1_IRQn);
	dma_deinit(DMA0, DMA_CH1);
	NVIC_ClearPendingIRQ(DMA0_Channel1_IRQn);

	/*
	 * BSP_SPI_Init()同时完成：
	 *
	 * SPI0初始化；
	 * PB3/PB4/PB5重映射；
	 * PA15软件CS推挽输出；
	 * CS默认拉高。
	 */
	if (BSP_SPI_Init(&hspi0) != BSP_SPI_OK)
	{
		error_inf_loop();
	}

	/*
	 * 确保所有设备均处于未选中状态。
	 *
	 * 当前设备表只有PA15一个CS。
	 */
	for (index = 0UL;
		 index < AS5047_DEVICE_COUNT;
		 index++)
	{
		CS_1((int)index);
	}

	AS5047_CS_Delay();

	dma_struct_para_init(&dmaInit);
	dmaInit.periph_addr = (uint32_t)&SPI_DATA(SPI0);
	dmaInit.periph_width = DMA_PERIPHERAL_WIDTH_16BIT;
	dmaInit.memory_addr = (uint32_t)&s_dmaRx;
	dmaInit.memory_width = DMA_MEMORY_WIDTH_16BIT;
	dmaInit.periph_inc = DMA_PERIPH_INCREASE_DISABLE;
	dmaInit.memory_inc = DMA_MEMORY_INCREASE_DISABLE;
	dmaInit.direction = DMA_PERIPHERAL_TO_MEMORY;
	dmaInit.number = 1U;
	dmaInit.priority = DMA_PRIORITY_HIGH;
	dma_init(DMA0, DMA_CH1, &dmaInit);
	dma_circulation_disable(DMA0, DMA_CH1);
	dma_memory_to_memory_disable(DMA0, DMA_CH1);
	dma_interrupt_enable(DMA0, DMA_CH1, DMA_INT_FTF | DMA_INT_ERR);
	/* ADC电流环优先级0，DMA优先级1：电流环内不等待此中断。 */
	nvic_irq_enable(DMA0_Channel1_IRQn, 1U, 0U);

	/* 先清除传感器旧错误，再同步取得首个有效角度。 */
	(void)AS5047_ReadData(0, ERRFL_AS5047P_VOL_REG_ADD);
	(void)AS5047_ReadData(0, AS5047_ANGLE_REGISTER);
	if (AS5047_AngleValid != 0U)
	{
		s_clearError = 0U;
	}

	/*
	 * 如需配置ABI模式，可在这里调用：
	 *
	 * AS5047_WriteData(
	 *     0,
	 *     SETTINGS1_AS5047P_nVOL_REG_ADD,
	 *     5U);
	 *
	 * AS5047_WriteData(
	 *     0,
	 *     SETTINGS2_AS5047P_nVOL_REG_ADD,
	 *     0U);
	 */
}

/*
 * 将当前位置写入零位寄存器。
 *
 * 注意：
 * 这里只写入ZPOSM、ZPOSL寄存器，
 * 不执行OTP永久烧录。
 */
void AS5047_SetZeroPosition(
	int devidx)
{
	uint16_t angleUncompensated;

	assert_idx(devidx);

	angleUncompensated = AS5047_ReadData(
		devidx,
		ANGLEUNC_AS5047P_VOL_REG_ADD);
	if (angleUncompensated == AS5047_INVALID_DATA)
	{
		return;
	}

	/*
	 * ZPOSM保存零位的bit13:6。
	 */
	(void)AS5047_WriteData(
		devidx,
		ZPOSM_AS5047P_nVOL_REG_ADD,
		(angleUncompensated >> 6U) & 0x00FFU);

	/*
	 * ZPOSL的bit5:0保存零位的bit5:0。
	 */
	(void)AS5047_WriteData(
		devidx,
		ZPOSL_AS5047P_nVOL_REG_ADD,
		angleUncompensated & 0x003FU);
}

/*
 * 保留原诊断函数。
 */
void AS5047_Diagnostics(void)
{
}

/*
 * 获取CORDIC磁场幅值。
 */
uint16_t AS5047D_Get_MAGCORDIC_Value(
	int devidx)
{
	return AS5047_ReadData(
		devidx,
		MAG_AS5047P_VOL_REG_ADD);
}

/*
 * 获取AGC值。
 */
unsigned int AS5047P_Get_AGC_Value(
	int devidx)
{
	uint16_t diaagc;

	diaagc = AS5047_ReadData(
		devidx,
		DIAAGC_AS5047P_VOL_REG_ADD);

	return (unsigned int)((diaagc >> 8U) & 0x00FFU);
}

/*
 * 获取14位零位值。
 */
uint16_t AS5047_Get_ZeroPosition(
	int devidx)
{
	uint16_t zposm;
	uint16_t zposl;

	zposm = AS5047_ReadData(
		devidx,
		ZPOSM_AS5047P_nVOL_REG_ADD);

	zposl = AS5047_ReadData(
		devidx,
		ZPOSL_AS5047P_nVOL_REG_ADD);

	/*
	 * 修复原代码中的拼接错误。
	 *
	 * 原代码：
	 *   (ZPOSM << 6) & (ZPOSL & 0x003F)
	 *
	 * 高位和低位不存在重叠，按位与会使结果恒为0，
	 * 正确操作应为按位或。
	 */
	return (uint16_t)(((zposm & 0x00FFU) << 6U) |
					  (zposl & 0x003FU));
}

/*
 * 获取错误标志寄存器。
 */
uint16_t AS5047_Get_ERRFL(
	int devidx)
{
	return AS5047_ReadData(
		devidx,
		ERRFL_AS5047P_VOL_REG_ADD);
}
