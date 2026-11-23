#include "solenoid.h"
#include "hardware/gpio.h"

static uint sol_pin;
static bool sol_active_high;
static bool sol_open;

void solenoid_init(uint pin, bool active_high) {
    sol_pin = pin;
    sol_active_high = active_high;
    gpio_init(sol_pin);
    gpio_set_dir(sol_pin, GPIO_OUT);
    solenoid_close();
}

void solenoid_open(void) {
    gpio_put(sol_pin, sol_active_high);
    sol_open = true;
}

void solenoid_close(void) {
    gpio_put(sol_pin, !sol_active_high);
    sol_open = false;
}

bool solenoid_is_open(void) {
    return sol_open;
}
