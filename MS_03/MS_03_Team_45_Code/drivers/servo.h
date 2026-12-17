#ifndef SERVO_H
#define SERVO_H

#include "pico/types.h"

// Hobby servo (SG90 / MG90S / MG996R) on a PWM pin, 50 Hz.
// Note: two pins on the same PWM slice share the frequency, so never put a
// servo on the same slice as a buzzer (GP6/7 and GP8/9 are buzzers -> avoid
// GP22/GP23 (slice 3) and GP24/GP25 (slice 4)).

#define SERVO_MIN_US 500     // pulse width at 0 deg   (tune if your servo hits its end stop)
#define SERVO_MAX_US 2500    // pulse width at 180 deg

void servo_init(uint pin);
void servo_write(uint pin, float angle_deg);   // 0..180, clamped

#endif
