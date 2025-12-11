#include "pico/stdlib.h"

// BLINK (GPIO 25)
#define LED_PIN 25


int main()
{
    // GPIO initialization
    gpio_init(LED_PIN);

    gpio_set_dir(LED_PIN, GPIO_OUT);

    while (1) {
        gpio_put(LED_PIN, 1);
        sleep_ms(5000);
        gpio_put(LED_PIN, 0);
        sleep_ms(5000);
    }
} 
