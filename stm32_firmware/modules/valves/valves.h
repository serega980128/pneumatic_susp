#ifndef VALVES_H
#define VALVES_H

#include <stdint.h>
#include "buttons.h"

typedef enum { CORNER_FL = 0, CORNER_FR, CORNER_RL, CORNER_RR } corner_t;

/* VAG valve functions (logical, remapped to physical outputs). */
typedef enum {
    VAG_VALVE_FL_FILL  = 0,
    VAG_VALVE_FR_FILL  = 1,
    VAG_VALVE_RL_FILL  = 2,
    VAG_VALVE_RR_FILL  = 3,
    VAG_VALVE_RECV_FILL = 4,   /* 5th valve: receiver ↔ gallery */
    VAG_VALVE_COMP_A   = 5,    /* compressor valve A (always on with permit) */
    VAG_VALVE_DUMP_B   = 6,    /* dump valve B (atmosphere) */
} vag_valve_t;

uint8_t valves_init(void);
void valves_set(corner_t corner, uint8_t up, uint8_t dn); /* momentary; up+dn together -> both off */
/* Auto-control shadow (ORed with panel+remote in flush; control law owns it,
 * manual apply_buttons owns the panel shadow — they must not share bits). */
void valves_ctrl_set(corner_t corner, uint8_t up, uint8_t dn);
void valves_apply_buttons(const buttons_state_t *b);
void valves_all_off(void);
void valves_compressor_set(uint8_t on);
void valves_exit_air_external_set(uint8_t on);
void valves_exit_air_vag_set(uint8_t on);
/* Web-forced outputs: gpa = GPA mask (bits as MCP OLATA), gpb3 = bits0..2 -> GPB1..3.
   Expires after 3 s without refresh (fail-safe). */
void valves_remote_set(uint8_t gpa, uint8_t gpb3);
uint8_t valves_eff_a(void);
uint8_t valves_eff_b(void);
void valves_poll(void); /* periodic flush so supervisor-driven GPB1..3 propagate */
uint8_t valves_remote_comp_request(void); /* fresh web COMP bit (remote GPB2) */
/* SERVICE output test overlay: raw MCP masks (GPA bits 0..7, GPB bits 0..7). */
void valves_test_set(uint8_t gpa, uint8_t gpb);
/* VAG: cached receiver pressure sampled by opening GPB3 + settle + ADC read. */
uint8_t valves_vag_rx_valid(void);
uint16_t valves_vag_rx_raw(void);
uint8_t valves_vag_rx_sampling(void);

/* VAG mode API */
void valves_vag_set(vag_valve_t v, uint8_t on);
void valves_vag_all_off(void);
void valves_pwm_peak_hold_init(void); /* PC5 software PWM (TIM7 ISR) for BTS6143D rail */
void valves_pwm_peak_hold_poll(void); /* manages 100% pull window + hold duty */
void valves_pwm_config(uint16_t freq_hz, uint8_t hold_steps); /* runtime tuning; hold_steps=0 resets */
uint16_t valves_avg_current_ma(void); /* filtered I_VALVES average, mA */
void valves_current_sample(uint16_t raw_counts); /* raw mux ch10 sample hook */

#endif
