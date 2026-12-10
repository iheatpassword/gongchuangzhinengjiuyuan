#include "uart_esp32.h"

#include "driver/uart.h"
#include "err_codes.h"

#include <stdint.h>

static int uart_esp32_send(uart_base_t *me, const uint8_t *data, uint32_t len)
{
    uart_esp32_t *self = container_of(me, uart_esp32_t, base);
    int ret = uart_write_bytes(self->uart_num, data, len);
    return (ret < 0) ? ERR_IO : ret;
}

static int uart_esp32_recv(uart_base_t *me, uint8_t *buf, uint32_t len, uint32_t timeout)
{
    uart_esp32_t *self = container_of(me, uart_esp32_t, base);
    int n;

    if (len == 0) return 0;
    if (timeout == 0) {
        n = uart_read_bytes(self->uart_num, buf, len, 0);
    } else {
        n = uart_read_bytes(self->uart_num, buf, 1, pdMS_TO_TICKS(timeout));
        if (n == 1 && len > 1) {
            int m = uart_read_bytes(self->uart_num, buf+1, len-1, 0);
            n = (m < 0) ? ERR_IO : m+1;
        }
    }
    return (n < 0) ? ERR_IO : n;
}

static int uart_esp32_flush_input(uart_base_t *me)
{
    uart_esp32_t *self = container_of(me, uart_esp32_t, base);
    return (uart_flush_input(self->uart_num) == ESP_OK) ? ERR_OK : ERR_IO;
}

static const uart_ops_t esp32_ops = {
    .send = uart_esp32_send,
    .recv = uart_esp32_recv,
    .flush_input = uart_esp32_flush_input
};

int uart_esp32_init(uart_esp32_t *me, const char *name, uart_port_t uart_num, int tx, int rx)
{
    int rc;
    esp_err_t err;

    if (!me)
        return ERR_INVAL;

    rc = uart_base_init(&me->base, name, &esp32_ops);
    if (rc != ERR_OK)
        return rc;

    me->uart_num = uart_num;
    me->tx_pin = tx;
    me->rx_pin = rx;

    // Set UART pins(TX: IO4, RX: IO5, RTS: IO18, CTS: IO19, DTR: UNUSED, DSR: UNUSED)
    err = uart_set_pin(uart_num, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK)
        return ERR_IO;

    return ERR_OK;
}
