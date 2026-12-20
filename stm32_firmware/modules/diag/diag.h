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

/* Map cold-start diagnostics onto canonical LINK_ERR_* bits (Appendix C) */
#include "link.h"
#define DIAG_ERR_ADC_CH0      LINK_ERR_HEIGHT_RANGE
#define DIAG_ERR_ADC_CH1      LINK_ERR_HEIGHT_RANGE
#define DIAG_ERR_ADC_CH2      LINK_ERR_HEIGHT_RANGE
#define DIAG_ERR_ADC_CH3      LINK_ERR_HEIGHT_RANGE
#define DIAG_ERR_ADC_CH4      LINK_ERR_PRESS_RANGE
#define DIAG_ERR_ADC_CH5      LINK_ERR_PRESS_RANGE
#define DIAG_ERR_ADC_CH6      LINK_ERR_PRESS_RANGE
#define DIAG_ERR_ADC_CH7      LINK_ERR_PRESS_RANGE
#define DIAG_ERR_ADC_CH8      LINK_ERR_UNDERVOLTAGE
#define DIAG_ERR_ADC_CH9      LINK_ERR_PASM_FAULT
#define DIAG_ERR_ADC_CH10     LINK_ERR_VALVE_RESPONSE
#define DIAG_ERR_ADC_CH11     LINK_ERR_COMP_TEMP
#define DIAG_ERR_ADC_CH12     LINK_ERR_PRESS_RANGE
#define DIAG_ERR_MUX_SEL      LINK_ERR_IO_SHORT_COLD
#define DIAG_ERR_BTN_STUCK    LINK_ERR_IO_SHORT_COLD
#define DIAG_ERR_VALVE_FAULT  LINK_ERR_VALVE_RESPONSE
#define DIAG_ERR_PASM_FAULT   LINK_ERR_PASM_FAULT
#define DIAG_ERR_RAIL_STUCK   LINK_ERR_POWER_STAGE_STUCK
#define DIAG_ERR_I2C_STUCK    LINK_ERR_I2C_BUS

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