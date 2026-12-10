#ifndef ENCODERS_H
#define ENCODERS_H

#include "platform_tim.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ENCODER_DIR_DOWN = -1,
    ENCODER_DIR_STOP = 0,
    ENCODER_DIR_UP   = 1
} encoder_direction_t;

typedef struct {
    const char *name;
    tim_handle tim;

    int32_t count;
    uint32_t last_raw;
    uint32_t period;
    bool invert_direction;

    encoder_direction_t direction;
} encoder_t;

int encoder_board_init(void);

int encoder_update(encoder_t *me);
int encoder_reset(encoder_t *me);

int32_t encoder_get_count(const encoder_t *me);
encoder_direction_t encoder_get_direction(const encoder_t *me);

extern encoder_t *encoder_l;
extern encoder_t *encoder_r;

#endif /* ENCODERS_H */
