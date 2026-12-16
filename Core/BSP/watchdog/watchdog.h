#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>
#include "err_codes.h"

/*
 * 独立看门狗 IWDG1，LSI 标称 32 kHz。
 * 一旦启动不能被软件关闭；只有控制任务可以调用 watchdog_feed()。
 * 注意：复位不等于切断动力，硬件急停/断电仍是最终安全手段。
 */

/* 在启动 IWDG 之前调用一次：锁存并清除上次复位原因。 */
uint32_t watchdog_capture_reset_cause(void);

/* 启动 IWDG1。当前支持 100..8190 ms，使用 LSI/64 标称刻度。 */
int watchdog_init(uint32_t timeout_ms);

/* 喂狗（写 IWDG_KR=0xAAAA）。 */
void watchdog_feed(void);

bool watchdog_is_enabled(void);
bool watchdog_reset_caused_by_iwdg(uint32_t reset_cause);

#endif /* WATCHDOG_H */
