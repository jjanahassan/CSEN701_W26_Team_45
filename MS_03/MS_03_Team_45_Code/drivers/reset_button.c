#include "reset_button.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"

static uint btn_pin;
static uint32_t btn_min_press_ms;

static volatile bool     btn_latched = false;
static volatile bool     btn_down = false;
static volatile uint32_t btn_fall_ms = 0;

static void btn_irq(uint gpio, uint32_t events) {
    if (gpio != btn_pin) return;
    uint32_t t = to_ms_since_boot(get_absolute_time());
    if (events & GPIO_IRQ_EDGE_FALL) {
        btn_fall_ms = t;
        btn_down = true;
    }
    if (events & GPIO_IRQ_EDGE_RISE) {
        if (btn_down && (t - btn_fall_ms) >= btn_min_press_ms) btn_latched = true;
        btn_down = false;
    }
}

void reset_button_init(uint pin, uint32_t min_press_ms) {
    btn_pin = pin;
    btn_min_press_ms = min_press_ms;
    btn_latched = false;
    btn_down = false;

    gpio_init(btn_pin);
    gpio_set_dir(btn_pin, GPIO_IN);
    gpio_pull_up(btn_pin);
    gpio_set_irq_enabled_with_callback(btn_pin, GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, true, &btn_irq);
}

bool reset_button_pressed(void) {
    if (btn_latched) {
        btn_latched = false;
        return true;
    }
    return false;
}

void reset_button_clear(void) {
    btn_latched = false;
}

bool reset_button_is_down(void) {
    return !gpio_get(btn_pin);
}
