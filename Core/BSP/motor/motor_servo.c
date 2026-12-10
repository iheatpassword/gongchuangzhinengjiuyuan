#include "motor_servo.h"
#include <stdint.h>

static int motor_servo_set_position(motor_base_t *me,
     uint16_t val)
{
    uint32_t duty;
    motor_servo_t *self = container_of(me, motor_servo_t, base);
    /* Preserve the existing angle mapping: 0 -> 2.5%, 180 -> 12.5%.
     * Timer frequency must be configured separately for the servo. */
    duty = 25u + 200u * val / 360u;
    tim_set_duty(self->tim, self->pwm_channel, duty);
    return ERR_OK;
}

static const motor_ops_t servo_ops = {
	.set_position = motor_servo_set_position,
};

int motor_servo_init(motor_servo_t *me, char *name,
    tim_handle tim, uint32_t pwm_channel)
{
    int rc;
    if (!me || !tim)
        return ERR_INVAL;
    rc = motor_base_init(&me->base, name, &servo_ops);
    if (rc != ERR_OK)
        return rc;
    me->tim = tim;
    me->pwm_channel = pwm_channel;
    tim_pwm_start(me->tim, me->pwm_channel);
    return motor_set_position(&me->base, 0);
}

