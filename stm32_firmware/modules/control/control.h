#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>
#include "buttons.h"

/* Classic closed-loop height control (F2 foundation).
 * Dormant until settings.calibrated (all corners recorded min+norm+max
 * points) — manual button control owns the valves otherwise. */
void control_init(void);
void control_poll(uint32_t now_ms, const buttons_state_t *btns);
/* Calibration permitted only in SERVICE (or sim bench) and at standstill. */
uint8_t control_calibration_allowed(void);

/* Piecewise-linear conversions over the learned points (either polarity). */
int16_t control_height_mm_x10(uint8_t corner, uint16_t raw);
uint16_t control_height_raw_from_mm_x10(uint8_t corner, int16_t mm_x10);
/* Pressure: corner sensors 0..3 = FL FR RL RR, receiver separate. */
int16_t control_press_bar_x10(uint8_t corner, uint16_t raw);
int16_t control_press_rx_bar_x10(uint16_t raw);
/* In VAG mode, all corners share system pressure (receiver / gallery).
 * Returns system pressure in bar x10. */
int16_t control_press_sys_bar_x10(void);

#endif
