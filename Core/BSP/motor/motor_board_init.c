#include "main.h"
#include "motors.h"
#include "motor_base.h"
#include "motor_tb6612.h"

#include "platform_gpio.h"
#include "platform_tim.h"

static motor_tb6612_t t_motor_l;  /* 左轮 */
static motor_tb6612_t t_motor_r;  /* 右轮 */

motor_base_t *motor_l;  /* 左轮 */
motor_base_t *motor_r;  /* 右轮 */

int motor_board_init(void)
{
    int rc;

    /* 左轮 A: direction=1, 正向即前进 */
    rc = motor_tb6612_init(&t_motor_l, "motor_l", AIN1_GPIO_Port, AIN1_Pin,
        AIN2_GPIO_Port, AIN2_Pin, &htim12, TIM_CHANNEL_1, 1);
    if (rc != 0) {
        return rc;
    }

    /* 右轮 B: direction=0, 正向即前进 */
    rc = motor_tb6612_init(&t_motor_r, "motor_r", BIN1_GPIO_Port, BIN1_Pin,
        BIN2_GPIO_Port, BIN2_Pin, &htim12, TIM_CHANNEL_2, 1);
    if (rc != 0) {
        return rc;
    }

    motor_l = &t_motor_l.base;
    motor_r = &t_motor_r.base;

    return ERR_OK;
}
