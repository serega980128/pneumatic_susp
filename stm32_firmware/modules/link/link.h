#ifndef LINK_H
#define LINK_H

#include <stdint.h>

/* Error sources for LED4 (AGENTS.md lamp rules): any new error condition
 * MUST add a bit here and raise it at the source via link_error_raise().
 * Bit numbering follows PLAN_2026-12-13 Appendix C. */
#define LINK_ERR_RX_FRAME         (1u << 0)
#define LINK_ERR_COMP_TEMP        (1u << 1)
#define LINK_ERR_COMP_DRYRUN      (1u << 2)
#define LINK_ERR_VALVE_RESPONSE   (1u << 3)  /* VALVE_NO_RESPONSE / VALVE_CURRENT */
#define LINK_ERR_HEIGHT_RANGE     (1u << 4)  /* HEIGHT_RANGE / HEIGHT_STUCK */
#define LINK_ERR_PRESS_RANGE      (1u << 5)
#define LINK_ERR_PASM_FAULT       (1u << 6)
#define LINK_ERR_CAN_LOST         (1u << 7)
#define LINK_ERR_UNDERVOLTAGE     (1u << 8)
#define LINK_ERR_SETTINGS         (1u << 9)  /* SETTINGS_CRC / CALIB_INVALID */
#define LINK_ERR_CALIB_INVALID    (1u << 9)
#define LINK_ERR_I2C_BUS          (1u << 10)
#define LINK_ERR_LEAK_RATE        (1u << 11)
#define LINK_ERR_IO_SHORT_COLD    (1u << 12)
#define LINK_ERR_POWER_STAGE_STUCK (1u << 13)
#define LINK_ERR_LIFT_DROOP       (1u << 14) /* lift/droop corner frozen */

/* Fail-safe classification (PLAN_2026-12-13 Appendix C):
 * Cat II system faults -> auto-control and compressor stop, manual panel stays alive. */
#define LINK_ERR_CAT2_SYS_MASK (LINK_ERR_SETTINGS | LINK_ERR_I2C_BUS | \
                                LINK_ERR_IO_SHORT_COLD | LINK_ERR_POWER_STAGE_STUCK | \
                                LINK_ERR_VALVE_RESPONSE)

void link_error_raise(uint32_t bit);
uint32_t link_error_mask(void); /* current active LINK_ERR_* bits */

void link_init(void);
void link_poll(void);
uint32_t link_uptime_ms(void);
uint8_t link_remote_gpa(void); /* fresh HID remote corner mask, 0 if stale */
uint8_t link_remote_gpb(void); /* fresh remote axle/all bits, 0 if stale */

#endif
