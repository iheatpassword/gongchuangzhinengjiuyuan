#include "motor_base.h"
#include "platform_tim.h"
#include <stdint.h>
#include <assert.h>
#include <math.h>

int motor_base_init(motor_base_t *me, const char *name,
    const motor_ops_t *ops)
{
    if (!me || !name || !ops)
        return ERR_INVAL;

    me->ops = ops;
    me->name = name;
    return ERR_OK;
}

int motor_coast(motor_base_t *me)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->coast)
        return ERR_NOSYS;
    return me->ops->coast(me);
}

int motor_brake(motor_base_t *me)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->brake)
        return ERR_NOSYS;
    return me->ops->brake(me);
}

int motor_set_speed(motor_base_t *me, int32_t val)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->set_speed)
        return ERR_NOSYS;
    /* Clamp before taking the magnitude, including INT32_MIN. */
    if (val > 1000) val = 1000;
    if (val < -1000) val = -1000;
    return me->ops->set_speed(me, val);
}

int motor_set_position(motor_base_t *me, uint16_t val)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->set_position)
        return ERR_NOSYS;
    return me->ops->set_position(me, val);
}

// int motor_turn_left(motor_base_t *l_me, motor_base_t *r_me,
//     uint16_t base_speed, uint16_t diff_speed)
// {
//     if (!l_me || !r_me)
//         return ERR_INVAL;

//     if (diff_speed > base_speed)
//         diff_speed = base_speed;

//     int rc;
//     rc  = motor_set_speed(l_me, base_speed - diff_speed);
//     rc |= motor_set_speed(r_me, base_speed + diff_speed);
//     rc |= motor_forward(l_me);
//     rc |= motor_forward(r_me);
//     return rc;
// }

// int motor_turn_right(motor_base_t *l_me, motor_base_t *r_me,
//     uint16_t base_speed, uint16_t diff_speed)
// {
//     if (!l_me || !r_me)
//         return ERR_INVAL;

//     if (diff_speed > base_speed)
//         diff_speed = base_speed;

//     int rc;
//     rc  = motor_set_speed(l_me, base_speed + diff_speed);
//     rc |= motor_set_speed(r_me, base_speed - diff_speed);
//     rc |= motor_forward(l_me);
//     rc |= motor_forward(r_me);
//     return rc;
// }
