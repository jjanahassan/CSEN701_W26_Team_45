#include "solenoid.h"
#include "hardware/gpio.h"

static uint sol_pin;
static uint sol_in1_pin;
static uint sol_in2_pin;
static bool sol_active_high;
static bool sol_open;
static bool sol_hbridge;

void solenoid_init(uint pin, bool active_high) {
    sol_hbridge = false;
    sol_pin = pin;
    sol_active_high = active_high;
    gpio_init(sol_pin);
    gpio_set_dir(sol_pin, GPIO_OUT);
    solenoid_close();
}

void solenoid_init_hbridge(uint en_pin, uint in1_pin, uint in2_pin) {
    sol_hbridge = true;
    sol_pin = en_pin;
    sol_in1_pin = in1_pin;
    sol_in2_pin = in2_pin;
    gpio_init(sol_pin);
    gpio_set_dir(sol_pin, GPIO_OUT);
    gpio_init(sol_in1_pin);
    gpio_set_dir(sol_in1_pin, GPIO_OUT);
    gpio_init(sol_in2_pin);
    gpio_set_dir(sol_in2_pin, GPIO_OUT);
    solenoid_close();
}

void solenoid_open(void) {
    if (sol_hbridge) {
        gpio_put(sol_in1_pin, 1);
        gpio_put(sol_in2_pin, 0);
        gpio_put(sol_pin, 1);
    } else {
        gpio_put(sol_pin, sol_active_high);
    }
    sol_open = true;
}

void solenoid_close(void) {
    if (sol_hbridge) {
        gpio_put(sol_pin, 0);
        gpio_put(sol_in1_pin, 0);
        gpio_put(sol_in2_pin, 0);
    } else {
        gpio_put(sol_pin, !sol_active_high);
    }
    sol_open = false;
}

bool solenoid_is_open(void) {
    return sol_open;
}
