#ifndef LEDS_H
#define LEDS_H

#include "led_base.h"

#include <stdint.h>

extern led_base_t *led1;
extern led_base_t *led2;
extern led_base_t *led3;
extern led_base_t *led4;

int led_board_init(void);

#endif /* LEDS_H */
