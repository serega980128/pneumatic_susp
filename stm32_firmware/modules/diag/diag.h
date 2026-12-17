#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>
#include <stdbool.h>

/* Cold-start I/O diagnostics (F6, PLAN_2026-12-13 block 6).
 * Runs once at startup (before control enable) when backup invalid (cold POR).
 * Checks ADC rails, IS tare, digital inputs, output pulse test, I2C.
 * Faulty channels isolated, logged via LINK_ERR_*, reported in web. */

typedef enum {
    DIAG_OK = 0,
    DIAG_ADC_RAIL_LOW,      /* <200 counts: short to GND or open */
    DIAG_ADC_RAIL_HIGH,     /* >3900 counts: short to +5V */
    DIAG_ADC_TCOMP_LOW,     /* I11 <=40: NTC short */
    DIAG_ADC_TCOMP_HIGH,    /* I11 >=4050: NTC open */
    DIAG_ADC_VCAR_IMPL,     /* V_CAR implausible */
    DIAG_IS_TARE_FAIL,      /* I_PASM/I_VALVES tare non-zero */
    DIAG_MUX_SEL_STUCK,     /* MUX select lines stuck */
    DIAG_BTN_STUCK,         /* button stuck pressed */
    DIAG_VALVE_OPEN,        /* valve coil open (0 current) */
    DIAG_VALVE_SHORT,       /* valve coil short (excess current) */
    DIAG_PASM_OPEN,         /* PASM strut open */
    DIAG_PASM_SHORT,        /* PASM strut short */
    DIAG_RAIL_STUCK_ON,     /* PC4/PC5 rail stuck on */
    DIAG_I2C_STUCK,         /* I2C bus stuck */
} diag_fault_t;

/* Fault bitmask for link layer (extend LINK_ERR_*) */
#define DIAG_ERR_ADC_CH0      (1u << 6)  /* height FL rail fault */
#define DIAG_ERR_ADC_CH1      (1u << 7)  /* height FR rail fault */
#define DIAG_ERR_ADC_CH2      (1u << 8)  /* height RL rail fault */
#define DIAG_ERR_ADC_CH3      (1u << 9)  /* height RR rail fault */
#define DIAG_ERR_ADC_CH4      (1u << 10) /* pressure FL rail fault */
#define DIAG_ERR_ADC_CH5      (1u << 11) /* pressure FR rail fault */
#define DIAG_ERR_ADC_CH6      (1u << 12) /* pressure RL rail fault */
#define DIAG_ERR_ADC_CH7      (1u << 13) /* pressure RR rail fault */
#define DIAG_ERR_ADC_CH8      (1u << 14) /* V_CAR rail fault */
#define DIAG_ERR_ADC_CH9      (1u << 15) /* I_PASM tare fault */
#define DIAG_ERR_ADC_CH10     (1u << 16) /* I_VALVES tare fault */
#define DIAG_ERR_ADC_CH11     (1u << 17) /* T_COMPRESSOR rail fault */
#define DIAG_ERR_ADC_CH12     (1u << 18) /* P_RECEIVER rail fault */
#define DIAG_ERR_MUX_SEL      (1u << 19) /* MUX select stuck */
#define DIAG_ERR_BTN_STUCK    (1u << 20) /* physical button stuck */
#define DIAG_ERR_VALVE_FAULT  (1u << 21) /* valve coil fault */
#define DIAG_ERR_PASM_FAULT   (1u << 22) /* PASM strut fault */
#define DIAG_ERR_RAIL_STUCK   (1u << 23) /* power rail stuck on */
#define DIAG_ERR_I2C_STUCK    (1u << 24) /* I2C bus stuck */

void diag_init(void);
/* Run cold-start diagnostics. Returns true if all critical checks passed.
 * Non-critical faults are logged but don't block startup. */
bool diag_cold_start(void);
/* Get fault mask for web/UI reporting */
uint32_t diag_get_fault_mask(void);
/* Check if specific channel is faulted */
bool diag_is_channel_faulted(uint8_t ch);

/* Hot-start: quick rails tare only (no output pulse test) */
void diag_hot_start_rails(void);

#endif