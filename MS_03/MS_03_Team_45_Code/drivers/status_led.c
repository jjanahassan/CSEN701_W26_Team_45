#include "status_led.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

static uint pins[3];
static bool anode;

void status_led_init(uint red_pin, uint green_pin, uint blue_pin, bool common_anode) {
    pins[0] = red_pin;
    pins[1] = green_pin;
    pins[2] = blue_pin;
    anode = common_anode;
    for (int i = 0; i < 3; i++) {
        if (pins[i] == STATUS_LED_NO_PIN) continue;
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
    }
    status_led_set(LED_OFF);
}

void status_led_set(led_color_t color) {
    for (int i = 0; i < 3; i++) {
        if (pins[i] == STATUS_LED_NO_PIN) continue;
        bool on = (color >> i) & 1;
        gpio_put(pins[i], anode ? !on : on);
    }
}

void status_led_flash(led_color_t color, uint times, uint on_ms, uint off_ms) {
    for (uint i = 0; i < times; i++) {
        status_led_set(color);
        sleep_ms(on_ms);
        status_led_set(LED_OFF);
        sleep_ms(off_ms);
    }
}
