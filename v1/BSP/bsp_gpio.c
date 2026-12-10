#include "bsp_gpio.h"

#include "gd32f30x_rcu.h"
#include "gd32f30x_gpio.h"

/*
 * 检查GPIO端口。
 */
static uint8_t BSP_GPIO_IsValidPort(
    uint32_t Port)
{
    if ((Port == GPIOA) ||
        (Port == GPIOB) ||
        (Port == GPIOC) ||
        (Port == GPIOD) ||
        (Port == GPIOE) ||
        (Port == GPIOF) ||
        (Port == GPIOG))
    {
        return 1U;
    }

    return 0U;
}

/*
 * 检查是否为单个有效GPIO引脚。
 */
static uint8_t BSP_GPIO_IsSinglePin(
    uint32_t Pin)
{
    if (Pin == 0UL)
    {
        return 0U;
    }

    /*
     * 不允许出现GPIO_PIN_0至GPIO_PIN_15以外的位。
     */
    if ((Pin & ~((uint32_t)GPIO_PIN_ALL)) != 0UL)
    {
        return 0U;
    }

    /*
     * 单个二进制位满足：
     *
     * Pin & (Pin - 1) == 0
     */
    if ((Pin & (Pin - 1UL)) != 0UL)
    {
        return 0U;
    }

    return 1U;
}

/*
 * 检查GPIO模式。
 *
 * bsp_gpio只管理普通GPIO，不管理复用功能GPIO。
 */
static uint8_t BSP_GPIO_IsValidMode(
    uint32_t Mode)
{
    if ((Mode == GPIO_MODE_AIN) ||
        (Mode == GPIO_MODE_IN_FLOATING) ||
        (Mode == GPIO_MODE_IPD) ||
        (Mode == GPIO_MODE_IPU) ||
        (Mode == GPIO_MODE_OUT_OD) ||
        (Mode == GPIO_MODE_OUT_PP))
    {
        return 1U;
    }

    return 0U;
}

/*
 * 检查输出速度。
 */
static uint8_t BSP_GPIO_IsValidSpeed(
    uint32_t Speed)
{
    if ((Speed == GPIO_OSPEED_2MHZ) ||
        (Speed == GPIO_OSPEED_10MHZ) ||
        (Speed == GPIO_OSPEED_50MHZ) ||
        (Speed == GPIO_OSPEED_MAX))
    {
        return 1U;
    }

    return 0U;
}

/*
 * 判断是否为普通输出模式。
 */
static uint8_t BSP_GPIO_IsOutputMode(
    uint32_t Mode)
{
    if ((Mode == GPIO_MODE_OUT_PP) ||
        (Mode == GPIO_MODE_OUT_OD))
    {
        return 1U;
    }

    return 0U;
}

/*
 * 检查GPIO对象中的端口和引脚。
 */
static uint8_t BSP_GPIO_IsValidPinObject(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (hgpio == 0)
    {
        return 0U;
    }

    if (BSP_GPIO_IsValidPort(hgpio->Port) == 0U)
    {
        return 0U;
    }

    if (BSP_GPIO_IsSinglePin(hgpio->Pin) == 0U)
    {
        return 0U;
    }

    return 1U;
}

/*
 * 检查完整GPIO配置。
 */
static uint8_t BSP_GPIO_IsValidConfig(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return 0U;
    }

    if (BSP_GPIO_IsValidMode(hgpio->Mode) == 0U)
    {
        return 0U;
    }

    if (BSP_GPIO_IsValidSpeed(hgpio->Speed) == 0U)
    {
        return 0U;
    }

    if ((hgpio->InitState != BSP_GPIO_LOW) &&
        (hgpio->InitState != BSP_GPIO_HIGH))
    {
        return 0U;
    }

    if ((hgpio->ActiveLevel != BSP_GPIO_ACTIVE_LOW) &&
        (hgpio->ActiveLevel != BSP_GPIO_ACTIVE_HIGH))
    {
        return 0U;
    }

    return 1U;
}

/*
 * 开启GPIO端口时钟。
 */
static BSP_GPIO_StatusTypeDef BSP_GPIO_EnableClock(
    uint32_t Port)
{
    if (Port == GPIOA)
    {
        rcu_periph_clock_enable(RCU_GPIOA);
    }
    else if (Port == GPIOB)
    {
        rcu_periph_clock_enable(RCU_GPIOB);
    }
    else if (Port == GPIOC)
    {
        rcu_periph_clock_enable(RCU_GPIOC);
    }
    else if (Port == GPIOD)
    {
        rcu_periph_clock_enable(RCU_GPIOD);
    }
    else if (Port == GPIOE)
    {
        rcu_periph_clock_enable(RCU_GPIOE);
    }
    else if (Port == GPIOF)
    {
        rcu_periph_clock_enable(RCU_GPIOF);
    }
    else if (Port == GPIOG)
    {
        rcu_periph_clock_enable(RCU_GPIOG);
    }
    else
    {
        return BSP_GPIO_ERROR;
    }

    return BSP_GPIO_OK;
}

/*
 * 初始化GPIO。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Init(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidConfig(hgpio) == 0U)
    {
        return BSP_GPIO_ERROR;
    }

    if (BSP_GPIO_EnableClock(hgpio->Port) != BSP_GPIO_OK)
    {
        return BSP_GPIO_ERROR;
    }

    /*
     * 输出模式下，先修改输出锁存寄存器，再切换引脚模式。
     *
     * 这样可以避免引脚切换为输出时，短暂出现错误电平。
     */
    if (BSP_GPIO_IsOutputMode(hgpio->Mode) != 0U)
    {
        if (hgpio->InitState == BSP_GPIO_HIGH)
        {
            gpio_bit_set(
                hgpio->Port,
                hgpio->Pin);
        }
        else
        {
            gpio_bit_reset(
                hgpio->Port,
                hgpio->Pin);
        }
    }

    gpio_init(
        hgpio->Port,
        hgpio->Mode,
        hgpio->Speed,
        hgpio->Pin);

    return BSP_GPIO_OK;
}

/*
 * 写入GPIO输出电平。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_WritePin(
    const BSP_GPIO_HandleTypeDef *hgpio,
    BSP_GPIO_PinStateTypeDef PinState)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_ERROR;
    }

    if (BSP_GPIO_IsOutputMode(hgpio->Mode) == 0U)
    {
        return BSP_GPIO_ERROR;
    }

    if (PinState == BSP_GPIO_HIGH)
    {
        gpio_bit_set(
            hgpio->Port,
            hgpio->Pin);
    }
    else if (PinState == BSP_GPIO_LOW)
    {
        gpio_bit_reset(
            hgpio->Port,
            hgpio->Pin);
    }
    else
    {
        return BSP_GPIO_ERROR;
    }

    return BSP_GPIO_OK;
}

/*
 * 读取GPIO引脚实际输入电平。
 */
BSP_GPIO_PinStateTypeDef BSP_GPIO_ReadPin(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_PIN_ERROR;
    }

    if (gpio_input_bit_get(
            hgpio->Port,
            hgpio->Pin) == SET)
    {
        return BSP_GPIO_HIGH;
    }

    return BSP_GPIO_LOW;
}

/*
 * 读取GPIO输出锁存寄存器。
 */
BSP_GPIO_PinStateTypeDef BSP_GPIO_ReadOutputPin(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_PIN_ERROR;
    }

    if (BSP_GPIO_IsOutputMode(hgpio->Mode) == 0U)
    {
        return BSP_GPIO_PIN_ERROR;
    }

    if (gpio_output_bit_get(
            hgpio->Port,
            hgpio->Pin) == SET)
    {
        return BSP_GPIO_HIGH;
    }

    return BSP_GPIO_LOW;
}

/*
 * 翻转GPIO输出。
 *
 * gpio_bit_set()和gpio_bit_reset()使用独立的位操作寄存器，
 * 不会影响同一端口上的其他引脚。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_TogglePin(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    BSP_GPIO_PinStateTypeDef currentState;

    currentState = BSP_GPIO_ReadOutputPin(hgpio);

    if (currentState == BSP_GPIO_HIGH)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_LOW);
    }

    if (currentState == BSP_GPIO_LOW)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_HIGH);
    }

    return BSP_GPIO_ERROR;
}

/*
 * 设置为逻辑有效状态。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Activate(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_ERROR;
    }

    if (hgpio->ActiveLevel == BSP_GPIO_ACTIVE_HIGH)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_HIGH);
    }

    if (hgpio->ActiveLevel == BSP_GPIO_ACTIVE_LOW)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_LOW);
    }

    return BSP_GPIO_ERROR;
}

/*
 * 设置为逻辑无效状态。
 */
BSP_GPIO_StatusTypeDef BSP_GPIO_Deactivate(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_ERROR;
    }

    if (hgpio->ActiveLevel == BSP_GPIO_ACTIVE_HIGH)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_LOW);
    }

    if (hgpio->ActiveLevel == BSP_GPIO_ACTIVE_LOW)
    {
        return BSP_GPIO_WritePin(
            hgpio,
            BSP_GPIO_HIGH);
    }

    return BSP_GPIO_ERROR;
}

/*
 * 判断GPIO是否处于逻辑有效状态。
 */
BSP_GPIO_ActiveStateTypeDef BSP_GPIO_IsActive(
    const BSP_GPIO_HandleTypeDef *hgpio)
{
    BSP_GPIO_PinStateTypeDef pinState;

    if (BSP_GPIO_IsValidPinObject(hgpio) == 0U)
    {
        return BSP_GPIO_ACTIVE_ERROR;
    }

    if (BSP_GPIO_IsValidMode(hgpio->Mode) == 0U)
    {
        return BSP_GPIO_ACTIVE_ERROR;
    }

    if ((hgpio->ActiveLevel != BSP_GPIO_ACTIVE_LOW) &&
        (hgpio->ActiveLevel != BSP_GPIO_ACTIVE_HIGH))
    {
        return BSP_GPIO_ACTIVE_ERROR;
    }

    /*
     * 模拟输入没有数字逻辑有效状态。
     */
    if (hgpio->Mode == GPIO_MODE_AIN)
    {
        return BSP_GPIO_ACTIVE_ERROR;
    }

    /*
     * 输出引脚读取输出锁存寄存器；
     * 输入引脚读取实际输入电平。
     */
    if (BSP_GPIO_IsOutputMode(hgpio->Mode) != 0U)
    {
        pinState = BSP_GPIO_ReadOutputPin(hgpio);
    }
    else
    {
        pinState = BSP_GPIO_ReadPin(hgpio);
    }

    if (pinState == BSP_GPIO_PIN_ERROR)
    {
        return BSP_GPIO_ACTIVE_ERROR;
    }

    if (hgpio->ActiveLevel == BSP_GPIO_ACTIVE_HIGH)
    {
        if (pinState == BSP_GPIO_HIGH)
        {
            return BSP_GPIO_ACTIVE;
        }
    }
    else
    {
        if (pinState == BSP_GPIO_LOW)
        {
            return BSP_GPIO_ACTIVE;
        }
    }

    return BSP_GPIO_INACTIVE;
}
