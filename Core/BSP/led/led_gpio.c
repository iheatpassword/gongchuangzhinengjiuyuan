#include "led_gpio.h"

static int led_gpio_on(led_base_t *me)
{
    led_gpio_t *self = container_of(me, led_gpio_t, base);
    me->is_on = true;
    if (me->is_high)
        gpio_write(self->port, self->pin, me->is_on);
    else
        gpio_write(self->port, self->pin, !me->is_on);
    return ERR_OK;
}

static int led_gpio_off(led_base_t *me)
{
    led_gpio_t *self = container_of(me, led_gpio_t, base);
    me->is_on = false;
    if (me->is_high)
        gpio_write(self->port, self->pin, me->is_on);
    else
        gpio_write(self->port, self->pin, !me->is_on);
    return ERR_OK;
}

static int led_gpio_toggle(led_base_t *me)
{
    if (me->is_on)
        led_gpio_off(me);
    else
        led_gpio_on(me);
    return ERR_OK;
}

static const led_ops_t gpio_ops = {
	.on  = led_gpio_on,
	.off = led_gpio_off,
    .toggle = led_gpio_toggle,
};

int led_gpio_init(led_gpio_t *me, const char *name, gpio_port port, gpio_pin pin, bool is_high)
{
	int rc;
	if (!me)
		return ERR_INVAL;
    rc = led_base_init(&me->base, name, &gpio_ops, is_high);
	if (rc != ERR_OK)
		return rc;
    me->port = port;
	me->pin = pin;
    led_off(&me->base);
	return ERR_OK;
}
