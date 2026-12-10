#include "leds.h"
#include "led_base.h"
#include "led_gpio.h"

#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "platform_gpio.h"

static led_gpio_t g_led1;
static led_gpio_t g_led2;
static led_gpio_t g_led3;
static led_gpio_t g_led4;

led_base_t *led1;
led_base_t *led2;
led_base_t *led3;
led_base_t *led4;

int led_board_init(void)
{
	int rc;

	rc = led_gpio_init(&g_led1, "led1", LED1_GPIO_Port, LED1_Pin, true);
	if (rc != ERR_OK) {
		// printf("[led_board] led_gpio_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}
	rc = led_gpio_init(&g_led2, "led2", LED2_GPIO_Port, LED2_Pin, true);
	if (rc != ERR_OK) {
		// printf("[led_board] led_gpio_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}
	rc = led_gpio_init(&g_led3, "led3", LED3_GPIO_Port, LED3_Pin, true);
	if (rc != ERR_OK) {
		// printf("[led_board] led_gpio_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}
	rc = led_gpio_init(&g_led4, "led4", LED4_GPIO_Port, LED4_Pin, true);
	if (rc != ERR_OK) {
		// printf("[led_board] led_gpio_init(ERR) failed, rc=%d\n", rc);
		return rc;
	}

	led1 = &g_led1.base;
	led2 = &g_led2.base;
	led3 = &g_led3.base;
	led4 = &g_led4.base;

	return ERR_OK;
}
