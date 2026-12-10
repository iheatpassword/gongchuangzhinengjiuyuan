#ifndef PLATFORM_TIM_H
#define PLATFORM_TIM_H

#include <stdbool.h>
#include <stdint.h>

#include "platform_def.h"

#if !defined(ST) && !defined(ST2) && !defined(ESP) && !defined(TI)
#define ST
#endif

#if defined(ST)
#include "tim.h"
typedef TIM_HandleTypeDef *tim_handle;
typedef uint32_t tim_channel;

#elif defined(ST2)
#include "mx_tim8.h"
typedef hal_tim_handle_t *tim_handle;
typedef hal_tim_channel_t tim_channel;

#elif defined(ESP)

#elif defined(TI)
typedef GPTIMER_Regs* tim_handle;
#endif

void tim_encoder_start(tim_handle tim);
uint32_t tim_get_count(tim_handle tim);
void tim_set_count(tim_handle tim, uint32_t count);
uint32_t tim_get_period(tim_handle tim);
void tim_pwm_start(tim_handle tim, tim_channel channel);
void tim_set_compare(tim_handle tim, tim_channel channel,
    uint32_t compare);

/* Edge-aligned, up-counting PWM1. 0..1000 = 0..100%; values above 1000 clamp.
 * Resolution is limited by ARR. ST2 also supports 100% at maximum ARR.
 * This function owns the compare-unit mode (PWM1 / forced active on ST2). */
void tim_set_duty(tim_handle tim, tim_channel channel, uint32_t duty);

#if defined (ST2)
tim_handle gethandle_tim8(void);
#endif

#endif /* PLATFORM_TIM_H */
