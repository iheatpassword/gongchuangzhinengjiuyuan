#ifndef PLATFORM_GPIO_H
#define PLATFORM_GPIO_H

#include <stdbool.h>
#include <stdint.h>

#include "platform_def.h"

#if !defined(ST) && !defined(ST2) && !defined(ESP) && !defined(TI)
#define ST
#endif

#if defined(ST)
#include "gpio.h"
typedef GPIO_TypeDef *gpio_port;
typedef uint16_t gpio_pin;

#elif defined(ST2)
#include "mx_gpio_default.h"
typedef hal_gpio_t gpio_port;
typedef uint32_t gpio_pin;

#elif defined(ESP)
#include "driver/gpio.h"
typedef void *gpio_port;
typedef gpio_num_t gpio_pin;

#elif defined(TI)
#include "ti_msp_dl_config.h"
typedef GPIO_Regs *gpio_port;
typedef uint32_t gpio_pin;
#endif

typedef bool gpio_state;

void gpio_write(gpio_port port, gpio_pin pin, gpio_state state);
gpio_state gpio_read(gpio_port port, gpio_pin pin);

#endif /* PLATFORM_GPIO_H */
