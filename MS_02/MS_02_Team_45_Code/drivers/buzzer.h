#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

void buzzer_init(const uint8_t pins[], uint8_t count);
void buzzer_play_tone(uint8_t index, uint32_t freq_hz);
void buzzer_stop(uint8_t index);
void buzzer_stop_all(void);

#endif