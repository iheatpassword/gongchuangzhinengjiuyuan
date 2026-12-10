#include "motor_drv.h"
#include <stdint.h>

static int motor_drv_coast(motor_base_t *me)
{
    motor_drv_t *self = container_of(me, motor_drv_t, base);
    self->state = COAST;
    tim_set_duty(self->tima, self->pwma_channel, 0);
    tim_set_duty(self->timb, self->pwmb_channel, 0);
    return ERR_OK;
}

static int motor_drv_brake(motor_base_t *me)
{
    motor_drv_t *self = container_of(me, motor_drv_t, base);

    self->state = BRAKE;
    tim_set_duty(self->tima, self->pwma_channel, 1000u);
    tim_set_duty(self->timb, self->pwmb_channel, 1000u);
    return ERR_OK;
}

static int motor_drv_set_speed(motor_base_t *me, int32_t val)
{
    motor_drv_t *self = container_of(me, motor_drv_t, base);

    uint32_t duty;
    bool forward;

    if (val < 0) {
        forward = false;
        duty = (uint32_t)(-(int64_t)val);
    } else {
        forward = true;
        duty = val;
    }

    if (self->invert_direction)
        forward = !forward;

    if (duty == 0u) {
        return motor_drv_brake(me);
    } else if (forward) {
        self->state = FORWARD;
        tim_set_duty(self->tima, self->pwma_channel, duty);
        tim_set_duty(self->timb, self->pwmb_channel, 0);
    } else {
        self->state = BACKWARD;
        tim_set_duty(self->tima, self->pwma_channel, 0);
        tim_set_duty(self->timb, self->pwmb_channel, duty);
    }

    return ERR_OK;
}

static const motor_ops_t drv_ops = {
    .coast = motor_drv_coast,
    .set_speed = motor_drv_set_speed,
    .brake = motor_drv_brake
};

int motor_drv_init(motor_drv_t *me, char *name,
    tim_handle tima, uint32_t pwma_channel,
    tim_handle timb, uint32_t pwmb_channel, bool invert_direction)
{
    int rc;
    if (!me || !tima || !timb)
        return ERR_INVAL;
    rc = motor_base_init(&me->base, name, &drv_ops);
    if (rc != ERR_OK)
        return rc;
    me->tima = tima;
    me->pwma_channel = pwma_channel;
    me->timb = timb;
    me->pwmb_channel = pwmb_channel;
    me->invert_direction = invert_direction;
    tim_pwm_start(me->tima, me->pwma_channel);
    tim_pwm_start(me->timb, me->pwmb_channel);
    return motor_coast(&me->base);
}
