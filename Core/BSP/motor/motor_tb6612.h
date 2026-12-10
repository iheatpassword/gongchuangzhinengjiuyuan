#ifndef MOTOR_TB6612_H
#define MOTOR_TB6612_H

#include "motor_base.h"
#include "platform_gpio.h"
#include "platform_tim.h"

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    motor_base_t base;
    gpio_port porta;
    uint32_t pina;
    gpio_port portb;
    uint32_t pinb;
    tim_handle tim;
    uint32_t pwm_channel;
    motor_state state;
    bool invert_direction;
} motor_tb6612_t;

int motor_tb6612_init(motor_tb6612_t *me, char *name,
    gpio_port porta, uint32_t pina, gpio_port portb, uint32_t pinb,
    tim_handle tim, uint32_t pwm_channel, bool invert_direction);

#endif /* MOTOR_TB6612_H */
