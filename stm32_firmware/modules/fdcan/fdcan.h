#ifndef FDCAN_H
#define FDCAN_H

#include <stdint.h>
#include <stdbool.h>

/* FDCAN1 driver for STM32G431 (PA11=RX, PA12=TX) + TJA1051T-3.
 * Two modes:
 *  1) OBD-II Mode 01 polling: PID 0x0D (speed km/h), 0x0C (RPM)
 *  2) Direct CAN learn: passive sniff + correlation with user actions
 * Speed result exposed via fdcan_speed_kmh() for control.c gating. */

typedef enum {
    FDCAN_SRC_NONE = 0,
    FDCAN_SRC_OBD  = 1,   /* OBD-II polling active */
    FDCAN_SRC_DIRECT = 2, /* Direct CAN learn active */
} fdcan_source_t;

void fdcan_init(void);
void fdcan_poll(uint32_t now_ms);

/* OBD-II polling control */
void fdcan_obd_start(void);          /* enable periodic PID requests */
void fdcan_obd_stop(void);           /* disable polling */
bool fdcan_obd_active(void);
void fdcan_obd_set_period(uint16_t ms); /* poll period ms, clamped 100..5000 */

/* Direct CAN learn mode */
void fdcan_learn_start(void);        /* start passive sniff */
void fdcan_learn_stop(void);         /* stop learn */
bool fdcan_learn_active(void);
void fdcan_learn_action(uint8_t action_id); /* user performed action (see below) */

/* Learn action IDs (correlate with CAN frames) */
#define FDCAN_ACT_SPEED_UP      1   /* accelerate */
#define FDCAN_ACT_SPEED_DOWN    2   /* decelerate/brake */
#define FDCAN_ACT_DOOR_OPEN     3   /* open door */
#define FDCAN_ACT_DOOR_CLOSE    4   /* close door */
#define FDCAN_ACT_HANDBRAKE_ON  5   /* pull handbrake */
#define FDCAN_ACT_HANDBRAKE_OFF 6   /* release handbrake */
#define FDCAN_ACT_IGN_ON        7   /* ignition on / engine start */
#define FDCAN_ACT_IGN_OFF       8   /* ignition off */

/* Candidate frame found during learn */
typedef struct {
    uint32_t id;          /* CAN ID (11 or 29 bit) */
    uint8_t  ide;         /* 0=std, 1=ext */
    uint8_t  dlc;         /* data length */
    uint8_t  data[8];     /* last seen data */
    uint8_t  changed[8];  /* which bytes changed during action */
    uint32_t timestamp;   /* ms when captured */
} fdcan_candidate_t;

/* Get learn candidates (filled during action) */
uint8_t fdcan_learn_get_candidates(fdcan_candidate_t *out, uint8_t max);
uint8_t fdcan_learn_candidates_count(void);
uint8_t fdcan_learn_get_candidates_offset(fdcan_candidate_t *out, uint8_t max, uint8_t offset);

/* Bind a candidate to a function (speed, rpm, door, handbrake, ignition) */
typedef enum {
    FDCAN_BIND_SPEED = 0,
    FDCAN_BIND_RPM   = 1,
    FDCAN_BIND_DOOR  = 2,
    FDCAN_BIND_HBRAKE = 3,
    FDCAN_BIND_IGN   = 4,
} fdcan_bind_fn_t;

bool fdcan_bind_candidate(uint8_t cand_idx, fdcan_bind_fn_t fn,
                          uint8_t byte_idx, uint8_t bit_mask, uint16_t scale);

/* Current vehicle speed (km/h) - from OBD or direct CAN */
uint16_t fdcan_speed_kmh(void);
uint16_t fdcan_rpm(void);
fdcan_source_t fdcan_source(void);

/* CAN bus health */
bool fdcan_bus_ok(void);
uint32_t fdcan_rx_count(void);
uint32_t fdcan_tx_count(void);
uint32_t fdcan_err_count(void);

#endif