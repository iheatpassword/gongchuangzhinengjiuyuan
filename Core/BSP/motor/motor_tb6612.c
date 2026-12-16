#include "motor_tb6612.h"
#include "motor_base.h"

static int motor_tb6612_forward(motor_base_t *me)
{
    motor_tb6612_t *self = container_of(me, motor_tb6612_t, base);
    self->state = FORWARD;
    if (self->invert_direction) {
        gpio_write(self->porta, self->pina, true);
        gpio_write(self->portb, self->pinb, false);
    } else {
        gpio_write(self->porta, self->pina, false);
        gpio_write(self->portb, self->pinb, true);
    }
    return ERR_OK;
}

static int motor_tb6612_backward(motor_base_t *me)
{
    motor_tb6612_t *self = container_of(me, motor_tb6612_t, base);
    self->state = BACKWARD;
    if (self->invert_direction) {
        gpio_write(self->porta, self->pina, false);
        gpio_write(self->portb, self->pinb, true);
    } else {
        gpio_write(self->porta, self->pina, true);
        gpio_write(self->portb, self->pinb, false);
    }
    return ERR_OK;
}

static int motor_tb6612_coast(motor_base_t *me)
{
    motor_tb6612_t *self = container_of(me, motor_tb6612_t, base);
    self->state = COAST;
    gpio_write(self->porta, self->pina, false);
    gpio_write(self->portb, self->pinb, false);
    return ERR_OK;
}

static int motor_tb6612_brake(motor_base_t *me)
{
    motor_tb6612_t *self = container_of(me, motor_tb6612_t, base);
    self->state = BRAKE;
    gpio_write(self->porta, self->pina, true);
    gpio_write(self->portb, self->pinb, true);
    return ERR_OK;
}

static int motor_tb6612_set_speed(motor_base_t *me, int32_t val)
{
    motor_tb6612_t *self = container_of(me, motor_tb6612_t, base);
    if (val > 0) {
        motor_tb6612_forward(me);
        tim_set_duty(self->tim, 
            self->pwm_channel, val);
    } else if (val < 0) {
        motor_tb6612_backward(me);
        tim_set_duty(self->tim, 
            self->pwm_channel, (uint32_t)(-(int64_t)val));
    } else {
        /* 刹车前先把比较值清零，避免方向引脚切到刹车后仍留着旧占空比。 */
        tim_set_duty(self->tim, self->pwm_channel, 0u);
        motor_tb6612_brake(me);
    }
    return ERR_OK;
}

static const motor_ops_t tb6612_ops = {
    .coast = motor_tb6612_coast,
    .set_speed = motor_tb6612_set_speed,
    .brake = motor_tb6612_brake,
};

int motor_tb6612_init(motor_tb6612_t *me, char *name,
    gpio_port porta, uint32_t pina, gpio_port portb, uint32_t pinb,
    tim_handle tim, uint32_t pwm_channel, bool invert_direction)
{
    int rc;
    if (!me || !tim)
        return ERR_INVAL;
    rc = motor_base_init(&me->base, name, &tb6612_ops);
    if (rc != ERR_OK)
        return rc;
    me->porta = porta;
	me->pina = pina;
    me->portb = portb;
    me->pinb = pinb;
    me->tim = tim;
    me->pwm_channel = pwm_channel;
    me->invert_direction = invert_direction;
    tim_pwm_start(me->tim, me->pwm_channel);
    return motor_coast(&me->base);
}
