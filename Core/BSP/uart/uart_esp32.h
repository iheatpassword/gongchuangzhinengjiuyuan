#ifndef UART_ESP32_H
#define UART_ESP32_H

#include "uart_base.h"

#include <stdint.h>

#include "driver/uart.h"

typedef struct {
    uart_base_t base;
    uart_port_t uart_num;
    int tx_pin;
    int rx_pin;
} uart_esp32_t;

int uart_esp32_init(uart_esp32_t *me, const char *name, uart_port_t uart_num, int tx, int rx);

#endif /* UART_ESP32_H */
