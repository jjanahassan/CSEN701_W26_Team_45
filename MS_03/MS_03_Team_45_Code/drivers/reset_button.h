#ifndef RESET_BUTTON_H
#define RESET_BUTTON_H

#include <stdbool.h>
#include <stdint.h>
#include "pico/types.h"

// Push button wired between a GPIO and GND (no resistor: the internal pull-up is used).
//   released = pin HIGH, pressed = pin LOW
// A 4-leg tactile button has two pairs of legs that are joined inside: use two legs that
// are diagonally opposite (one to the GPIO, one to GND).
//
// A press is latched by an interrupt, so it is never missed while the program is busy in
// a blocking step (LCD messages, motor sequence, ...). It only counts if the pin stays LOW
// for at least min_press_ms, so contact bounce and servo/motor noise are ignored.
//
// Note: this driver installs the GPIO interrupt callback (the SDK allows only one per core).

void reset_button_init(uint pin, uint32_t min_press_ms);

// Returns true once per press (when the button is released after a valid press).
bool reset_button_pressed(void);

// Forget any press that has been latched but not yet read.
void reset_button_clear(void);

// Live pin state: true while the button is held down (pin LOW). For debugging wiring.
bool reset_button_is_down(void);

#endif
