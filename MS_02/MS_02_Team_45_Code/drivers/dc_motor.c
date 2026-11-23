#include "dc_motor.h"
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

#define MOTOR_PWM_HZ 1000   // 1 kHz works well with L298N; TB6612 also fine

static uint pin_en, pin_in1, pin_in2;

void dc_motor_init(uint en_pin, uint in1_pin, uint in2_pin) {
    pin_en = en_pin;
    pin_in1 = in1_pin;
    pin_in2 = in2_pin;

    gpio_init(pin_in1);
    gpio_set_dir(pin_in1, GPIO_OUT);
    gpio_init(pin_in2);
    gpio_set_dir(pin_in2, GPIO_OUT);

    gpio_set_function(pin_en, GPIO_FUNC_PWM);
    uint slice = pwm_gpio_to_slice_num(pin_en);
    // wrap = 254 -> 255 steps, so the level is directly the 0..255 speed value
    // (255 = always on, 128 = ~50 %)
    float div = (float)clock_get_hz(clk_sys) / (MOTOR_PWM_HZ * 255.0f);
    pwm_set_clkdiv(slice, div);
    pwm_set_wrap(slice, 254);
    pwm_set_gpio_level(pin_en, 0);
    pwm_set_enabled(slice, true);

    dc_motor_stop();
}

void dc_motor_set(int speed) {
    if (speed > 255) speed = 255;
    if (speed < -255) speed = -255;

    if (speed == 0) {
        dc_motor_stop();
        return;
    }
    gpio_put(pin_in1, speed > 0);
    gpio_put(pin_in2, speed < 0);
    int level = speed > 0 ? speed : -speed;
    pwm_set_gpio_level(pin_en, (uint16_t)level);   // 255 -> 100 %
}

void dc_motor_stop(void) {
    // Brake: both inputs equal with EN high stops quickly, then release
    gpio_put(pin_in1, 0);
    gpio_put(pin_in2, 0);
    pwm_set_gpio_level(pin_en, 0);
}
