#include "uart_base.h"

#include <assert.h>

int uart_base_init(uart_base_t *me, const char *name, const uart_ops_t *ops)
{
    if (!me || !name || !ops)
        return ERR_INVAL;

    me->ops = ops;
    me->name = name;
    return ERR_OK;
}

int uart_send(uart_base_t *me, const uint8_t *data, uint32_t len)
{
    if (!me || !data)
        return ERR_INVAL;
    assert(me->ops && me->ops->send &&
           "uart_send: subclass must implement send()");
    return me->ops->send(me, data, len);
}

int uart_recv(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout)
{
    if (!me || !buf)
        return ERR_INVAL;
    assert(me->ops && me->ops->recv &&
           "uart_recv: subclass must implement recv()");
    return me->ops->recv(me, buf, len, timeout);
}

int uart_flush_input_base(uart_base_t *me)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    assert(me->ops && me->ops->flush_input &&
            "uart_flush_input: subclass must implement flush_input()");
    return me->ops->flush_input(me);
}

int uart_ctl(uart_base_t *me, uint32_t cmd, void *arg)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->ctl)
        return ERR_NOSYS;
    return me->ops->ctl(me, cmd, arg);
}

int uart_get_stats(uart_base_t *me, uart_stats_t *stats)
{
    if (!me || !stats)
        return ERR_INVAL;
    return uart_ctl(me, UART_CTL_GET_STATS, stats);
}

int uart_clear_stats(uart_base_t *me)
{
    if (!me)
        return ERR_INVAL;
    return uart_ctl(me, UART_CTL_CLEAR_STATS, NULL);
}

int uart_rx_start(uart_base_t *me, uart_rx_byte_fn cb, void *ctx)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->rx_start)
        return ERR_NOSYS;
    return me->ops->rx_start(me, cb, ctx);
}

int uart_rx_stop(uart_base_t *me)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->rx_stop)
        return ERR_NOSYS;
    return me->ops->rx_stop(me);
}

int uart_read(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->read)
        return ERR_NOSYS;
    return me->ops->read(me, buf, len, timeout_ms);
}

int uart_write_async(uart_base_t *me, const uint8_t *data, uint32_t len)
{
    if (!me || !me->ops)
        return ERR_INVAL;
    if (!me->ops->write_async)
        return ERR_NOSYS;
    return me->ops->write_async(me, data, len);
}
