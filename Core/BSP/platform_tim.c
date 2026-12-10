#include "platform_tim.h"
#include <stdint.h>

void tim_encoder_start(tim_handle tim)
{
#if defined(ST)
    HAL_TIM_Encoder_Start(tim, TIM_CHANNEL_ALL);
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    return 0u;
#endif
}

uint32_t tim_get_count(tim_handle tim)
{
#if defined(ST)
    return __HAL_TIM_GET_COUNTER(tim);
#elif defined(ST2)
    return HAL_TIM_GetCounter(tim);
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    return 0u;
#endif
}

void tim_set_count(tim_handle tim, uint32_t count)
{
#if defined(ST)
    __HAL_TIM_SET_COUNTER(tim, count);
#elif defined(ST2)
    HAL_TIM_SetCounter(tim, count);
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    return 0u;
#endif
}

uint32_t tim_get_period(tim_handle tim)
{
#if defined(ST)
    return __HAL_TIM_GET_AUTORELOAD(tim);
#elif defined (ST2)
    return HAL_TIM_GetPeriod(tim);
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    return 0u;
#endif
}

void tim_pwm_start(tim_handle tim, tim_channel channel)
{
#if defined(ST)
    HAL_TIM_PWM_Start(tim, channel);
#elif defined (ST2)
    HAL_TIM_OC_StartChannel(tim, channel);
    if (HAL_TIM_GetState(tim) == HAL_TIM_STATE_IDLE) {
        HAL_TIM_Start(tim);
    }
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    DL_Timer_startCounter(tim);
#endif
}

void tim_set_compare(tim_handle tim, tim_channel channel,
    uint32_t compare)
{
#if defined(ST)
    __HAL_TIM_SET_COMPARE(tim, channel, compare);
#elif defined (ST2)
    HAL_TIM_OC_SetCompareUnitPulse(tim, 
        hal_tim_oc_channel_to_compare_unit(channel), compare);
#elif defined(ESP)
    return 0u;
#elif defined(TI)
    return 0u;
#endif
}

void tim_set_duty(tim_handle tim, tim_channel channel, uint32_t duty)
{
    if (duty > 1000u) duty = 1000u;
    uint32_t compare = (uint64_t)tim_get_period(tim) * duty / 1000u;
    tim_set_compare(tim, channel, compare);
}

#if defined (ST2)
tim_handle gethandle_tim8(void)
{
    return mx_tim8_gethandle();
}
#endif
