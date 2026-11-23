#ifndef TOUCH_PAD_H
#define TOUCH_PAD_H

#include <stdbool.h>
#include <stdint.h>

void touch_pad_init(const uint8_t pins[], uint8_t count);
bool touch_pad_is_pressed(uint8_t index);

#endif