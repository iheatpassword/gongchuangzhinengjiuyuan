#ifndef LED_BASE_H
#define LED_BASE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "err_codes.h"

#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))

struct led_base;
struct led_ops;
typedef struct led_base led_base_t;
typedef struct led_ops led_ops_t;

struct led_ops {
	int (*on)(led_base_t *me);
	int (*off)(led_base_t *me);
    
    int (*toggle)(led_base_t *me);
	int (*set_brightness)(led_base_t *me, uint8_t brightness);
};

struct led_base {
    const char *name;
    const led_ops_t *ops;
    bool is_on;
    bool is_high;
};

int led_base_init(led_base_t *me, const char *name, const led_ops_t *ops, bool is_high);

/*
 * 统一返回码：0 为成功，< 0 为错误码（见 err_codes.h）。
 * on/off 为必须实现的操作；toggle/set_brightness 为可选操作。
 */
int led_on(led_base_t *me);
int led_off(led_base_t *me);
int led_toggle(led_base_t *me);
int led_set_brightness(led_base_t *me, uint8_t val);

#endif /* LED_BASE_H */
