#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>

void buzzer_init(void);
/* Momentary: sounds while set, auto-off after 3 s without refresh. */
void buzzer_set(uint8_t on);
void buzzer_poll(void);
void buzzer_set_tone(uint8_t on, uint16_t freq_hz); /* freq 0 = keep previous */
uint8_t buzzer_is_on(void);

#endif
