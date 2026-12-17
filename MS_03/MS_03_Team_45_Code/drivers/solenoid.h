#ifndef SOLENOID_H
#define SOLENOID_H

#include <stdbool.h>
#include "pico/types.h"

// Solenoid lock driven through a logic-level MOSFET, transistor or relay module.
// The GPIO only switches the driver - never connect the solenoid to the Pico pin directly.
//   energised   -> plunger pulled in  -> lock OPEN
//   de-energised -> spring pushes out -> lock CLOSED

// active_high = true for MOSFET/transistor boards and most relay modules marked "H".
// Use false for relay modules that switch on with a LOW input.
void solenoid_init(uint pin, bool active_high);
// L298N/L293D style H-bridge output.
void solenoid_init_hbridge(uint en_pin, uint in1_pin, uint in2_pin);
void solenoid_open(void);    // energise
void solenoid_close(void);   // de-energise
bool solenoid_is_open(void);

#endif
