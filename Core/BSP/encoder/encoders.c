#include "encoders.h"
#include "err_codes.h"
#include "tim.h"
#include <stdint.h>

static int encoder_init(encoder_t *me, const char *name, tim_handle tim,
                        bool invert_direction)
{
    uint32_t raw;
    uint32_t period;

    if (!me || !name || !tim)
        return ERR_INVAL;

    me->name = name;
    me->tim = tim;
    me->count = 0;
    me->last_raw = 0u;
    me->period = 0u;
    me->invert_direction = invert_direction;

    period = tim_get_period(tim);
    if (period < 2u || period == UINT32_MAX)
        return ERR_STATE;

    tim_encoder_start(tim);
    raw = tim_get_count(tim);

    me->period = period;
    me->last_raw = raw;
    me->direction = ENCODER_DIR_STOP;

    return ERR_OK;
}

int encoder_update(encoder_t *me)
{
    uint32_t raw;
    uint32_t period;
    uint32_t span;
    uint32_t forward;
    int delta;

    if (!me)
        return ERR_INVAL;
    if (!me->tim)
        return ERR_STATE;

    raw = tim_get_count(me->tim);
    period = tim_get_period(me->tim);

    if (period < 2u || period == UINT32_MAX)
        return ERR_STATE;

    // 同步arr 不产生位置增量
    if (period != me->period) {
        me->period = period;
        me->last_raw = raw;
        me->direction = ENCODER_DIR_STOP;
        return ERR_OK;
    }

    span = period + 1u;

    if (raw >= me->last_raw)
        forward = raw - me->last_raw;
    else
        forward = (span - me->last_raw) + raw;

    if (forward == 0u)
        delta = 0;
    else if (forward <= span / 2u)
        delta = (int32_t)forward;
    else
        delta = -(int32_t)(span-forward);

    if (me->invert_direction)
        delta = -delta;

    if (delta > 0)
        me->direction = ENCODER_DIR_UP;
    else if (delta < 0)
        me->direction = ENCODER_DIR_DOWN;
    else
        me->direction = ENCODER_DIR_STOP;
    me->count += delta;
    me->last_raw = raw;

    return ERR_OK;
}

int encoder_reset(encoder_t *me)
{
    if (!me)
        return ERR_INVAL;
    if (!me->tim)
        return ERR_STATE;

    tim_set_count(me->tim, 0u);


    me->count = 0;
    me->last_raw = tim_get_count(me->tim);
    me->direction = ENCODER_DIR_STOP;

    return ERR_OK;
}

int32_t encoder_get_count(const encoder_t *me)
{
    return me->count;
}

encoder_direction_t encoder_get_direction(const encoder_t *me)
{
    return me->direction;
}

/* -------------------- */

static encoder_t t_encoder_l;
static encoder_t t_encoder_r;

encoder_t *encoder_l;
encoder_t *encoder_r;

int encoder_board_init(void)
{
	int rc;

	rc = encoder_init(&t_encoder_l, "encoder_l", &htim2, true);
	if (rc != ERR_OK) {
		// printf("[encoder_board] encoder_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}

    rc = encoder_init(&t_encoder_r, "encoder_r", &htim3, false);
	if (rc != ERR_OK) {
		// printf("[encoder_board] encoder_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}

	encoder_l = &t_encoder_l;
	encoder_r = &t_encoder_r;

	return ERR_OK;
}
