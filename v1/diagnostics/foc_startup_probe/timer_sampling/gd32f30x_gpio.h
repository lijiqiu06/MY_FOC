#include "gd32f30x.h"
#define GPIOA 0U
#define GPIOB 1U
#define GPIO_TIMER0_FULL_REMAP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_OSPEED_50MHZ 3U
#define GPIO_PIN_8 BIT(8)
#define GPIO_PIN_9 BIT(9)
#define GPIO_PIN_10 BIT(10)
#define GPIO_PIN_13 BIT(13)
#define GPIO_PIN_14 BIT(14)
#define GPIO_PIN_15 BIT(15)
void gpio_pin_remap_config(uint32_t remap, ControlStatus state);
void gpio_init(uint32_t port, uint32_t mode, uint32_t speed, uint32_t pins);
