#ifndef MOTOR_BASE_H
#define MOTOR_BASE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "err_codes.h"

#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))

struct motor_base;
struct motor_ops;
typedef struct motor_base motor_base_t;
typedef struct motor_ops motor_ops_t;

typedef enum {
    COAST = 0,
    FORWARD,
    BACKWARD,
    BRAKE
} motor_state;

struct motor_ops {
    int (*coast)(motor_base_t *me);
    int (*brake)(motor_base_t *me);
    int (*set_speed)(motor_base_t *me, int32_t speed);
    int (*set_position)(motor_base_t *me, uint16_t position);
};

struct motor_base {
    const char *name;
    const motor_ops_t *ops;
};

int motor_base_init(motor_base_t *me, const char *name,
    const motor_ops_t *ops);

int motor_coast(motor_base_t *me);
int motor_brake(motor_base_t *me);
/* -1000..1000: sign selects direction, magnitude is duty in 0.1% units.
 * Out-of-range values clamp; zero retains the driver's braking behavior. */
int motor_set_speed(motor_base_t *me, int32_t val);
int motor_set_position(motor_base_t *me, uint16_t val);

// int motor_turn_left(motor_base_t *l_me, motor_base_t *r_me,
//     uint16_t base_speed, uint16_t diff_speed);
// int motor_turn_right(motor_base_t *l_me, motor_base_t *r_me,
//     uint16_t base_speed, uint16_t diff_speed);

#endif /* MOTOR_BASE_H */
