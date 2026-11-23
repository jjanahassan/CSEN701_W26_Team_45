#include "buzzer.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"

static uint8_t buz_pins[4];
static uint8_t buz_count = 0;

void buzzer_init(const uint8_t pins[], uint8_t count) {
    buz_count = (count > 4) ? 4 : count;
    for (uint8_t i = 0; i < buz_count; i++) {
        buz_pins[i] = pins[i];
        gpio_set_function(buz_pins[i], GPIO_FUNC_PWM);
        uint slice = pwm_gpio_to_slice_num(buz_pins[i]);
        pwm_set_enabled(slice, false);
    }
}

void buzzer_play_tone(uint8_t index, uint32_t freq_hz) {
    if (index >= buz_count || freq_hz == 0) return;
    uint8_t pin = buz_pins[index];
    uint slice = pwm_gpio_to_slice_num(pin);
    uint channel = pwm_gpio_to_channel(pin);

    uint32_t clock = clock_get_hz(clk_sys); // 125 MHz default
    uint32_t divider = 16;
    uint32_t wrap = (clock / divider) / freq_hz - 1;

    pwm_set_clkdiv(slice, (float)divider);
    pwm_set_wrap(slice, wrap);
    pwm_set_chan_level(slice, channel, wrap / 2); // 50% duty cycle square wave
    pwm_set_enabled(slice, true);
}

void buzzer_stop(uint8_t index) {
    if (index >= buz_count) return;
    // Mute only this pin's channel. Don't disable the whole slice: neighbouring
    // pins (GP6/GP7, GP8/GP9) share a PWM slice and would be silenced too.
    uint8_t pin = buz_pins[index];
    pwm_set_chan_level(pwm_gpio_to_slice_num(pin), pwm_gpio_to_channel(pin), 0);
}

void buzzer_stop_all(void) {
    for (uint8_t i = 0; i < buz_count; i++) buzzer_stop(i);
}