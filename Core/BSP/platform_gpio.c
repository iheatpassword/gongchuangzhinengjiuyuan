#include "platform_gpio.h"

void gpio_write(gpio_port port, gpio_pin pin, gpio_state state)
{
#if defined(ST)
    HAL_GPIO_WritePin(port, pin, state ? 1 : 0);
#elif defined(ST2)
    HAL_GPIO_WritePin(port, pin, state ? 1 : 0);
#elif defined(ESP)
    (void)port;
    gpio_set_level(pin, state ? 1 : 0);
#elif defined(TI)
    if (state) DL_GPIO_setPins(port, pin);
    else DL_GPIO_clearPins(port, pin);
#endif
}

gpio_state gpio_read(gpio_port port, gpio_pin pin)
{
#if defined(ST)
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET;
#elif defined(ESP)
    (void)port;
    return gpio_get_level(pin) != 0;
#elif defined(TI)
    return (DL_GPIO_readPins(port, pin) & pin) != 0u;
#else
    (void)port;
    (void)pin;
    return false;
#endif
}
