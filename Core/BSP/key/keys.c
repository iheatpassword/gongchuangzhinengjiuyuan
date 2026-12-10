#include "keys.h"

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include "platform_gpio.h"

#define delay_ms(ms) vTaskDelay(pdMS_TO_TICKS(ms))

uint8_t key1_clicked(void)
{
    static uint8_t pressed = 0;
    if (gpio_read(KEY1_GPIO_Port, KEY1_Pin) && !pressed) {
        delay_ms(10);
        if (gpio_read(KEY1_GPIO_Port, KEY1_Pin)) {
            pressed = 1;
            return 1;
        }
    }
    if (pressed && !gpio_read(KEY1_GPIO_Port, KEY1_Pin)) {
        pressed = 0;
    }
    return 0;
}

uint8_t key2_clicked(void)
{
    static uint8_t pressed = 0;
    if (gpio_read(KEY2_GPIO_Port, KEY2_Pin) && !pressed) {
        delay_ms(10);
        if (gpio_read(KEY2_GPIO_Port, KEY2_Pin)) {
            pressed = 1;
            return 1;
        }
    }
    if (pressed && !gpio_read(KEY2_GPIO_Port, KEY2_Pin)) {
        pressed = 0;
    }
    return 0;
}

uint8_t key3_clicked(void)
{
    static uint8_t pressed = 0;
    if (gpio_read(KEY3_GPIO_Port, KEY3_Pin) && !pressed) {
        delay_ms(10);
        if (gpio_read(KEY3_GPIO_Port, KEY3_Pin)) {
            pressed = 1;
            return 1;
        }
    }
    if (pressed && !gpio_read(KEY3_GPIO_Port, KEY3_Pin)) {
        pressed = 0;
    }
    return 0;
}

uint8_t key4_clicked(void)
{
    static uint8_t pressed = 0;
    if (!gpio_read(KEY4_GPIO_Port, KEY4_Pin) && !pressed) {
        delay_ms(10);
        if (!gpio_read(KEY4_GPIO_Port, KEY4_Pin)) {
            pressed = 1;
            return 1;
        }
    }
    if (pressed && gpio_read(KEY4_GPIO_Port, KEY4_Pin)) {
        pressed = 0;
    }
    return 0;
}
