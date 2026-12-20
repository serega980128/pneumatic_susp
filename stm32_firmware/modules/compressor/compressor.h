#ifndef COMPRESSOR_H
#define COMPRESSOR_H

#include <stdint.h>

#define COMP_STATE_OFF      (0u)
#define COMP_STATE_RUN      (1u)
#define COMP_STATE_UNLOAD   (2u)
#define COMP_STATE_COOLDOWN (3u)
#define COMP_STATE_FAULT    (4u)

void compressor_init(void);
void compressor_poll(void);

/* Logical air request (web/remote/manual). Supervisor decides the rest. */
void compressor_request_set(uint8_t on);
uint8_t compressor_request_eff(void); /* logical request incl. remote web bit */
/* Lift-droop inhibit (control): compressor must not start, RUN stops. */
void compressor_set_inhibit(uint8_t on);
uint8_t compressor_permit(void);    /* GPB2 output (permission relay) */
uint8_t compressor_valve_a(void);   /* GPB1 output (compressor run valve) */
uint8_t compressor_dump(void);      /* GPB3 supervisor unload request */
uint8_t compressor_state(void);
int16_t compressor_temp_x10(void);  /* degC*10, INT16_MIN when sensor invalid */
uint8_t compressor_attempts(void);
uint32_t compressor_run_seconds(void);
void compressor_set_thresholds(int16_t stop_x10, int16_t restart_x10);
void compressor_fault_clear(void);  /* SERVICE: clear dry/temp latches, attempts */
int16_t compressor_temp_stop_x10(void);
int16_t compressor_temp_restart_x10(void);

#endif
