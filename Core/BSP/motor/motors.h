#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>
#include "motor_base.h"

extern motor_base_t *motor_l;  /* 左轮 */
extern motor_base_t *motor_r;  /* 右轮 */

int motor_board_init(void);

#endif /* MOTORS_H */
