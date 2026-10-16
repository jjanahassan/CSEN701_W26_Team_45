#include <stdbool.h>
#include <stdio.h>

#include "pico/cyw43_arch.h"
#include "pico/stdlib.h"

// Raspberry Pi Pico W pin mapping.
// The onboard LED is controlled through the CYW43 wireless chip.
#define SET_BUTTON_PIN 2u
#define RESET_BUTTON_PIN 3u
#define DEBOUNCE_MS 20u

static bool button_is_stably_pressed(uint pin, bool pressed_level) {
    if (gpio_get(pin) != pressed_level) {
        return false;
    }

    sleep_ms(DEBOUNCE_MS);
    return gpio_get(pin) == pressed_level;
}

int main(void) {
    stdio_init_all();

    if (cyw43_arch_init() != 0) {
        return 1;
    }
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);

    // Confirm successful startup with three short flashes.
    for (int flash = 0; flash < 3; ++flash) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
        sleep_ms(200);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
        sleep_ms(200);
    }

    // Positive logic: GP2 is pulled LOW and connects to 3V3 when pressed.
    gpio_init(SET_BUTTON_PIN);
    gpio_set_dir(SET_BUTTON_PIN, GPIO_IN);
    gpio_pull_down(SET_BUTTON_PIN);

    // Negative logic: GP3 is pulled HIGH and connects to GND when pressed.
    gpio_init(RESET_BUTTON_PIN);
    gpio_set_dir(RESET_BUTTON_PIN, GPIO_IN);
    gpio_pull_up(RESET_BUTTON_PIN);

    printf("Pico W set/reset button system started.\r\n");

    while (true) {
        if (button_is_stably_pressed(SET_BUTTON_PIN, true)) {
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, true);
            printf("SET pressed: LED on.\r\n");

            while (gpio_get(SET_BUTTON_PIN)) {
                sleep_ms(1);
            }
        }

        // RESET is checked second, so it wins if both buttons are pressed.
        if (button_is_stably_pressed(RESET_BUTTON_PIN, false)) {
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
            printf("RESET pressed: LED off.\r\n");

            while (!gpio_get(RESET_BUTTON_PIN)) {
                sleep_ms(1);
            }
        }

        sleep_ms(1);
    }
}
