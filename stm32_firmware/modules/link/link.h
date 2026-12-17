#ifndef LINK_H
#define LINK_H

#include <stdint.h>

/* Error sources for LED4 (AGENTS.md lamp rules): any new error condition
 * MUST add a bit here and raise it at the source via link_error_raise(). */
#define LINK_ERR_RX_FRAME    (1u << 0)
#define LINK_ERR_COMP_TEMP   (1u << 1)
#define LINK_ERR_COMP_DRYRUN (1u << 2)
#define LINK_ERR_CALIB_INVALID (1u << 3)
#define LINK_ERR_HEIGHT_RANGE  (1u << 4)
#define LINK_ERR_LIFT_DROOP    (1u << 5)

void link_error_raise(uint32_t bit);

void link_init(void);
void link_poll(void);
uint32_t link_uptime_ms(void);
uint8_t link_remote_gpa(void); /* fresh HID remote corner mask, 0 if stale */
uint8_t link_remote_gpb(void); /* fresh remote axle/all bits, 0 if stale */

#endif
