#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include "pico/types.h"

// RGB status LED (or three separate red/green/blue LEDs), simple on/off per colour.

typedef enum {
    LED_OFF     = 0,
    LED_RED     = 1 << 0,
    LED_GREEN   = 1 << 1,
    LED_BLUE    = 1 << 2,
    LED_YELLOW  = LED_RED | LED_GREEN,
    LED_CYAN    = LED_GREEN | LED_BLUE,
    LED_MAGENTA = LED_RED | LED_BLUE,
    LED_WHITE   = LED_RED | LED_GREEN | LED_BLUE,
} led_color_t;

// Pass STATUS_LED_NO_PIN for a colour you don't have (e.g. only red + green LEDs).
#define STATUS_LED_NO_PIN 0xFFFFFFFFu

// common_anode = true  -> LED's long/common leg goes to 3V3 (pin LOW = on)
// common_anode = false -> LED's long/common leg goes to GND (pin HIGH = on)
void status_led_init(uint red_pin, uint green_pin, uint blue_pin, bool common_anode);
void status_led_set(led_color_t color);

// Blocking: flash `color` `times` times (on_ms on, off_ms off), then turn off.
void status_led_flash(led_color_t color, uint times, uint on_ms, uint off_ms);

#endif
