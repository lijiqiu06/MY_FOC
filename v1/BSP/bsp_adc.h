#ifndef BSP_ADC_H
#define BSP_ADC_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include "gd32f30x.h"
#include "gd32f30x_adc.h"

/*
 * ADC引脚：
 *
 * PA0 -> ADC0_IN0 -> U相电流 ADC_IU1
 * PA1 -> ADC1_IN1 -> V相电流 ADC_IV1
 * PA4 -> ADC0/ADC1_IN4 -> 母线电压 VCC_ADC
 */

/* 电流采样 */
#define BSP_ADC_CURRENT_U_PERIPH ADC0
#define BSP_ADC_CURRENT_U_CHANNEL ADC_CHANNEL_0

#define BSP_ADC_CURRENT_V_PERIPH ADC1
#define BSP_ADC_CURRENT_V_CHANNEL ADC_CHANNEL_1

/* 母线电压采样 */
#define BSP_ADC_VBUS_PERIPH ADC0
#define BSP_ADC_VBUS_CHANNEL ADC_CHANNEL_4

/* ADC为12位 */
#define BSP_ADC_FULL_SCALE 4095UL

/*
 * ADC时钟：
 * APB2 = 120 MHz
 * ADC  = APB2 / 6 = 20 MHz
 */
#define BSP_ADC_CLOCK_HZ 20000000UL

/*
 * 电流运放输出阻抗通常较低。
 * 13.5采样周期 + 12.5转换周期：
 * (13.5 + 12.5) / 20 MHz = 1.3 us
 */
#define BSP_ADC_CURRENT_SAMPLE_TIME ADC_SAMPLETIME_13POINT5

/*
 * 母线分压电阻阻值通常较大，因此使用更长采样时间。
 * (239.5 + 12.5) / 20 MHz = 12.6 us
 *
 * 母线电压不在电流环中连续读取，采用低频软件触发。
 */
#define BSP_ADC_VBUS_SAMPLE_TIME ADC_SAMPLETIME_239POINT5

/* ADC0/ADC1中断优先级 */
#define BSP_ADC_IRQ_PREEMPT_PRIORITY 0U
#define BSP_ADC_IRQ_SUB_PRIORITY 0U

typedef enum
{
    BSP_ADC_OK = 0U,
    BSP_ADC_ERROR,
    BSP_ADC_BUSY,
    BSP_ADC_NOT_READY
} BSP_ADC_StatusTypeDef;

/* 一次同步采样得到的两相原始电流ADC值 */
typedef struct
{
    uint16_t IU;
    uint16_t IV;
} BSP_ADC_CurrentRawTypeDef;

/*
    * 初始化ADC0和ADC1。
    *
    * ADC0/ADC1：
    *   双ADC插入同步模式
    *   TIMER0_TRGO触发
    *
    * ADC0常规组：
    *   常规组
    *   软件触发
    */
BSP_ADC_StatusTypeDef BSP_ADC_Init(void);

/*
    * 获取最近一次TIMER0触发得到的两相电流值。
    *
    * 返回值：
    *   0：当前还没有完成过电流采样
    *   非0：已经完成的电流采样序号
    */
uint32_t BSP_ADC_CurrentGetLatest(
    BSP_ADC_CurrentRawTypeDef *Current);

/*
    * ADC0/ADC1共用中断处理。
    * 需要在ADC0_1_IRQHandler()中调用。
    */
void BSP_ADC_IRQHandler(void);

/*
    * 两相电流转换完成回调。
    *
    * 本函数运行在ADC0_1中断中，用户可以在其他.c文件中
    * 重新定义该函数，用于执行FOC电流环。
    */
void BSP_ADC_CurrentConvCpltCallback(void);

/*
    * 启动一次母线电压转换。
    *
    * 该函数非阻塞。调用后，通过BSP_ADC_VBusPoll()
    * 检查转换是否完成。
    */
BSP_ADC_StatusTypeDef BSP_ADC_VBusStart(void);

/*
    * 查询母线电压ADC是否转换完成。
    *
    * BSP_ADC_OK：
    *   转换完成，结果写入Raw
    *
    * BSP_ADC_BUSY：
    *   仍在转换
    *
    * BSP_ADC_NOT_READY：
    *   尚未调用BSP_ADC_VBusStart()
    */
BSP_ADC_StatusTypeDef BSP_ADC_VBusPoll(
    uint16_t *Raw);

/* 获取最近一次完成的母线电压ADC值 */
uint16_t BSP_ADC_VBusGetLatest(void);

/*
    * 将母线电压ADC原始值换算成mV。
    *
    * VBus
    *  |
    * RTop
    *  |
    *  +------ PA4/VCC_ADC
    *  |
    * RBottom
    *  |
    * GND
    *
    * VRefMv：ADC参考电压，例如3300
    * RTopOhm、RBottomOhm：实际分压电阻值
    */
uint32_t BSP_ADC_VBusRawToMillivolt(
    uint16_t Raw,
    uint32_t VRefMv,
    uint32_t RTopOhm,
    uint32_t RBottomOhm);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ADC_H */
