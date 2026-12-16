#include "watchdog.h"

#include "stm32h7xx.h"

#define IWDG_KEY_START     0x0000CCCCu
#define IWDG_KEY_WRITE     0x00005555u
#define IWDG_KEY_RELOAD    0x0000AAAAu

/* PR=4 -> /64；LSI 32 kHz 时每个计数值名义 2 ms。 */
#define IWDG_PRESCALER_64  4u
#define IWDG_TICKS_PER_MS_NUM 64u
#define IWDG_TICKS_PER_MS_DEN 32000u

static bool s_enabled;
static uint32_t s_reset_cause;
static bool s_reset_captured;

uint32_t watchdog_capture_reset_cause(void)
{
    if (!s_reset_captured) {
        s_reset_cause = RCC->RSR;
        RCC->RSR |= RCC_RSR_RMVF;
        s_reset_captured = true;
    }
    return s_reset_cause;
}

int watchdog_init(uint32_t timeout_ms)
{
    if (s_enabled)
        return ERR_STATE;
    if (timeout_ms < 100u || timeout_ms > 8190u)
        return ERR_INVAL;

    (void)watchdog_capture_reset_cause();

    /*
     * 一个重装周期 = (RLR + 1) * 预分频 / LSI。
     * 2 ms 一格，因此 RLR = timeout_ms / 2 - 1。
     */
    uint32_t reload = (uint32_t)(((uint64_t)timeout_ms * IWDG_TICKS_PER_MS_DEN) /
                                 (1000u * IWDG_TICKS_PER_MS_NUM)) - 1u;
    if (reload > 0xFFFu)
        return ERR_INVAL;

    IWDG1->KR = IWDG_KEY_START;
    IWDG1->KR = IWDG_KEY_WRITE;
    IWDG1->PR = IWDG_PRESCALER_64;
    IWDG1->RLR = reload;

    /*
     * 寄存器更新最多需要几个 LSI 周期。做有界忙等；不依赖 HAL IWDG 模块
     * 或 SysTick，因为本函数在调度器启动前调用。
     */
    uint32_t guard = 2000000u;
    while ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)) != 0u &&
           guard-- > 0u) {
        __NOP();
    }
    if ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)) != 0u)
        return ERR_TIMEOUT;

    IWDG1->KR = IWDG_KEY_RELOAD;
    s_enabled = true;
    return ERR_OK;
}

void watchdog_feed(void)
{
    if (s_enabled)
        IWDG1->KR = IWDG_KEY_RELOAD;
}

bool watchdog_is_enabled(void)
{
    return s_enabled;
}

bool watchdog_reset_caused_by_iwdg(uint32_t reset_cause)
{
    return (reset_cause & RCC_RSR_IWDG1RSTF) != 0u;
}
