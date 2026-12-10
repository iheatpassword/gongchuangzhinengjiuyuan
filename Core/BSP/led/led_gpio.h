#ifndef LED_GPIO_H
#define LED_GPIO_H

#include "led_base.h"

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "platform_gpio.h"

typedef struct {
    led_base_t base;
    gpio_port port;
    gpio_pin pin;
} led_gpio_t;

int led_gpio_init(led_gpio_t *me, const char *name, gpio_port port, gpio_pin pin, bool is_high);

#endif /* LED_GPIO_H */
