#ifndef MOTOR_DRV_H
#define MOTOR_DRV_H

#include "motor_base.h"
#include "platform_gpio.h"
#include "platform_tim.h"

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    motor_base_t base;
    tim_handle tima;
    uint32_t pwma_channel;
    tim_handle timb;
    uint32_t pwmb_channel;
    motor_state state;
    bool invert_direction;
} motor_drv_t;

int motor_drv_init(motor_drv_t *me, char *name,
    tim_handle tima, uint32_t pwma_channel,
    tim_handle timb, uint32_t pwmb_channel, bool invert_direction);

#endif /* MOTOR_DRV_H */
