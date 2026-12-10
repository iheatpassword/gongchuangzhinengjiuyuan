#include "led_base.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

int led_base_init(led_base_t *me, const char *name, const led_ops_t *ops, bool is_high)
{
    if (!me || !name || !ops)
        return ERR_INVAL;

    me->ops = ops;
    me->name = name;
    me->is_high = is_high;
    me->is_on = false;
    return ERR_OK;
}

int led_on(led_base_t *me)
{
    if (!me)
        return ERR_INVAL;
    assert(me->ops && me->ops->on &&
           "led_on: subclass must implement on()");
    return me->ops->on(me);
}

int led_off(led_base_t *me)
{
    if (!me)
        return ERR_INVAL;
    assert(me->ops && me->ops->off &&
           "led_off: subclass must implement off()");
    return me->ops->off(me);
}

int led_toggle(led_base_t *me)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->toggle)
        return ERR_OK;
    return me->ops->toggle(me);
}

int led_set_brightness(led_base_t *me, uint8_t val)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->set_brightness)
        return ERR_OK;
    return me->ops->set_brightness(me, val);
}
