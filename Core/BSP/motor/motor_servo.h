#ifndef MOTOR_SERVO_H
#define MOTOR_SERVO_H

#include "motor_base.h"
#include "platform_tim.h"

#include <stdint.h>

typedef struct {
    motor_base_t base;
    tim_handle tim;
    uint32_t pwm_channel;
} motor_servo_t;

int motor_servo_init(motor_servo_t *me, char *name,
    tim_handle tim, uint32_t pwm_channel);

#endif /* MOTOR_SERVO_H */
