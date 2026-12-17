#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>
#include "mcp23017.h"

typedef struct {
    uint8_t up_fl, dn_fl, up_fr, dn_fr, up_rl, dn_rl, up_rr, dn_rr;
    uint8_t up_fax, dn_fax, up_rax, dn_rax;
    uint8_t up_all, dn_all;
    uint8_t raw_a, raw_b; /* last raw MCP23017 ports (telemetry) */
} buttons_state_t;

uint8_t buttons_init(void);
uint8_t buttons_poll(buttons_state_t *out);

#endif
