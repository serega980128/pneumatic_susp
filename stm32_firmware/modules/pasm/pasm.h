#ifndef PASM_H
#define PASM_H

#include <stdint.h>

/* PASM damper PWM (phase F4 test slice): TIM1 CH1..4 on PC0..3, 200 Hz.
 * Corners: 0=FL 1=FR 2=RL 3=RR (corners_t order). Duty is raw % for now;
 * profile mapping, Vcar compensation and engine-running power policy
 * come with the full F4 logic (PLAN_2026-12-13 block 3). */
void pasm_init(void);
void pasm_set_duty(uint8_t corner, uint8_t duty_pct);
uint8_t pasm_duty(uint8_t corner);
void pasm_set_duty_from_profile(uint8_t profile);
void pasm_poll(uint32_t now_ms);
uint8_t pasm_engine_running(void);

#endif
