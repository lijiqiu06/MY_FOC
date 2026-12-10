#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>

#include "gd32f30x.h"
#include "gd32f30x_gpio.h"

/*
 * 函数执行状态。
 */
typedef enum
{
    BSP_GPIO_OK = 0U,
    BSP_GPIO_ERROR
} BSP_GPIO_StatusTypeDef;

/*
 * GPIO物理电平。
 *
 * BSP_GPIO_PIN_ERROR只用于读取函数返回错误，
 * 不能作为输出电平传入写函数。
 */
typedef enum
{
    BSP_GPIO_LOW = 0U,
    BSP_GPIO_HIGH,
    BSP_GPIO_PIN_ERROR
} BSP_GPIO_PinStateTypeDef;

/*
 * GPIO逻辑有效电平。
 *
 * 例如：
 *   LED低电平点亮：BSP_GPIO_ACTIVE_LOW
 *   LED高电平点亮：BSP_GPIO_ACTIVE_HIGH
 */
typedef enum
{
    BSP_GPIO_ACTIVE_LOW = 0U,
    BSP_GPIO_ACTIVE_HIGH
} BSP_GPIO_ActiveLevelTypeDef;

/*
 * GPIO逻辑状态。
 */
typedef enum
{
    BSP_GPIO_INACTIVE = 0U,
    BSP_GPIO_ACTIVE,
    BSP_GPIO_ACTIVE_ERROR
} BSP_GPIO_ActiveStateTypeDef;

/*
 * GPIO引脚对象。
 *
 * 一个对象只允许表示一个GPIO引脚，不允许使用：
 *
 *   GPIO_PIN_0 | GPIO_PIN_1
 *
 * 这样的多引脚掩码。
 */
typedef struct
{
    uint32_t Port;
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Speed;

    BSP_GPIO_PinStateTypeDef InitState;
    BSP_GPIO_ActiveLevelTypeDef ActiveLevel;
} BSP_GPIO_HandleTypeDef;

/*
 * 推挽输出初始化宏。
 *
 * 默认使用50MHz输出速度。
 */
#define BSP_GPIO_OUTPUT_PP_INIT(PORT, PIN, INITIAL, ACTIVE_LEVEL) \
    BSP_GPIO_OUTPUT_PP_INIT_EX(                                  \
        PORT,                                                     \
        PIN,                                                      \
        GPIO_OSPEED_50MHZ,                                        \
        INITIAL,                                                  \
        ACTIVE_LEVEL)

/*
 * 可指定输出速度的推挽输出初始化宏。
 */
#define BSP_GPIO_OUTPUT_PP_INIT_EX(                              \
    PORT, PIN, SPEED, INITIAL, ACTIVE_LEVEL)                     \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_OUT_PP,                                        \
        (SPEED),                                                 \
        (INITIAL),                                               \
        (ACTIVE_LEVEL)                                           \
    }

/*
 * 开漏输出初始化宏。
 *
 * 默认使用50MHz输出速度。
 */
#define BSP_GPIO_OUTPUT_OD_INIT(PORT, PIN, INITIAL, ACTIVE_LEVEL) \
    BSP_GPIO_OUTPUT_OD_INIT_EX(                                  \
        PORT,                                                     \
        PIN,                                                      \
        GPIO_OSPEED_50MHZ,                                        \
        INITIAL,                                                  \
        ACTIVE_LEVEL)

/*
 * 可指定输出速度的开漏输出初始化宏。
 */
#define BSP_GPIO_OUTPUT_OD_INIT_EX(                              \
    PORT, PIN, SPEED, INITIAL, ACTIVE_LEVEL)                     \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_OUT_OD,                                        \
        (SPEED),                                                 \
        (INITIAL),                                               \
        (ACTIVE_LEVEL)                                           \
    }

/*
 * 上拉输入初始化宏。
 */
#define BSP_GPIO_INPUT_PULLUP_INIT(PORT, PIN, ACTIVE_LEVEL)      \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_IPU,                                           \
        GPIO_OSPEED_2MHZ,                                        \
        BSP_GPIO_LOW,                                            \
        (ACTIVE_LEVEL)                                           \
    }

/*
 * 下拉输入初始化宏。
 */
#define BSP_GPIO_INPUT_PULLDOWN_INIT(PORT, PIN, ACTIVE_LEVEL)    \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_IPD,                                           \
        GPIO_OSPEED_2MHZ,                                        \
        BSP_GPIO_LOW,                                            \
        (ACTIVE_LEVEL)                                           \
    }

/*
 * 浮空输入初始化宏。
 */
#define BSP_GPIO_INPUT_FLOATING_INIT(PORT, PIN, ACTIVE_LEVEL)    \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_IN_FLOATING,                                   \
        GPIO_OSPEED_2MHZ,                                        \
        BSP_GPIO_LOW,                                            \
        (ACTIVE_LEVEL)                                           \
    }

/*
 * 模拟输入初始化宏。
 *
 * 模拟输入没有有效电平概念，ActiveLevel字段固定填充为高有效。
 */
#define BSP_GPIO_ANALOG_INIT(PORT, PIN)                          \
    {                                                            \
        (PORT),                                                  \
        (PIN),                                                   \
        GPIO_MODE_AIN,                                           \
        GPIO_OSPEED_2MHZ,                                        \
        BSP_GPIO_LOW,                                            \
        BSP_GPIO_ACTIVE_HIGH                                     \
    }

/*
 * 初始化一个GPIO对象。
 *
 * 功能：
 *   1. 检查端口、引脚和配置参数
 *   2. 自动开启GPIO端口时钟
 *   3. 输出模式下预先写入初始电平
 *   4. 配置GPIO工作模式
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Init(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 写入GPIO物理电平。
 *
 * 仅允许用于推挽输出或开漏输出。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_WritePin(
    const BSP_GPIO_HandleTypeDef *hgpio,
    BSP_GPIO_PinStateTypeDef PinState);

/*
 * 读取GPIO输入寄存器中的实际引脚电平。
 *
 * 配置错误时返回BSP_GPIO_PIN_ERROR。
 */
BSP_GPIO_PinStateTypeDef BSP_GPIO_ReadPin(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 读取GPIO输出锁存寄存器。
 *
 * 仅允许用于推挽输出或开漏输出。
 * 配置错误时返回BSP_GPIO_PIN_ERROR。
 */
BSP_GPIO_PinStateTypeDef BSP_GPIO_ReadOutputPin(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 翻转GPIO输出电平。
 *
 * 当前电平从输出锁存寄存器读取，而不是从输入寄存器读取。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_TogglePin(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 将GPIO置为逻辑有效状态。
 *
 * 高有效对象：输出高电平
 * 低有效对象：输出低电平
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Activate(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 将GPIO置为逻辑无效状态。
 *
 * 高有效对象：输出低电平
 * 低有效对象：输出高电平
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Deactivate(
    const BSP_GPIO_HandleTypeDef *hgpio);

/*
 * 判断GPIO当前是否处于逻辑有效状态。
 *
 * 输出模式读取输出锁存寄存器；
 * 输入模式读取输入寄存器；
 * 模拟输入返回BSP_GPIO_ACTIVE_ERROR。
 */
BSP_GPIO_ActiveStateTypeDef BSP_GPIO_IsActive(
    const BSP_GPIO_HandleTypeDef *hgpio);

#ifdef __cplusplus
}
#endif

#endif /* BSP_GPIO_H */
