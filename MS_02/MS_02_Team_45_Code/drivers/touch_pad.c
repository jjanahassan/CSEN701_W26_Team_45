#include "touch_pad.h"
#include "hardware/gpio.h"

static uint8_t pad_pins[4];
static uint8_t pad_count = 0;

void touch_pad_init(const uint8_t pins[], uint8_t count) {
    pad_count = (count > 4) ? 4 : count;
    for (uint8_t i = 0; i < pad_count; i++) {
        pad_pins[i] = pins[i];
        gpio_init(pad_pins[i]);
        gpio_set_dir(pad_pins[i], GPIO_IN);
        gpio_pull_down(pad_pins[i]); // Keeps input LOW when untouched
    }
}

bool touch_pad_is_pressed(uint8_t index) {
    if (index >= pad_count) return false;
    return gpio_get(pad_pins[index]);
}