#ifndef DC_MOTOR_H
#define DC_MOTOR_H

#include "pico/types.h"

// DC motor through an H-bridge driver (L298N / L293D / TB6612 style):
//   EN  (ENA / PWMA) -> speed, PWM
//   IN1, IN2         -> direction
// Speed uses the Arduino-style 0..255 scale from the project description
// (255 = full speed, 128 = half speed).
//
// The EN pin must be on a PWM slice not used by the buzzers (GP6-9) or
// servos (GP18/19, GP26) because the motor uses a different PWM frequency.

void dc_motor_init(uint en_pin, uint in1_pin, uint in2_pin);

// speed: -255..255. Positive = clockwise (CW), negative = counter-clockwise (CCW).
// If the motor turns the wrong way, swap the two motor wires on the driver.
void dc_motor_set(int speed);

void dc_motor_stop(void);   // active brake, then coast

#endif
