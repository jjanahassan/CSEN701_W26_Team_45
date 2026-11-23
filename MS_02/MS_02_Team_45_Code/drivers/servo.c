#include "servo.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#define SERVO_PERIOD_US 20000   // 50 Hz

void servo_init(uint pin) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin);
    // 1 PWM tick = 1 us
    pwm_set_clkdiv(slice, (float)clock_get_hz(clk_sys) / 1000000.0f);
    pwm_set_wrap(slice, SERVO_PERIOD_US - 1);
    pwm_set_enabled(slice, true);
    servo_write(pin, 90);
}

void servo_write(uint pin, float angle_deg) {
    if (angle_deg < 0) angle_deg = 0;
    if (angle_deg > 180) angle_deg = 180;
    uint16_t us = (uint16_t)(SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle_deg / 180.0f);
    pwm_set_gpio_level(pin, us);
}
