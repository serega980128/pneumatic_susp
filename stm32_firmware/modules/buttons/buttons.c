#include "buttons.h"
#include "mcp23017.h"
#include "link.h"

#define BTN_ADDR 0x20u
/* MCP23017 pins are pulled up (GPPU); optocoupler output pulls down when pressed.
   Verify on bench (LED1 temp indicator): if inverted, flip this define. */
#define BTN_PRESSED_LEVEL 0u

static mcp23017_t s_btn;

uint8_t buttons_init(void)
{
    uint8_t ok = mcp23017_init(&s_btn, BTN_ADDR, 0xFFu, 0xFFu); /* all inputs */
    ok = (uint8_t)(ok & mcp23017_write_reg(&s_btn, MCP_GPPUA, 0xFFu));
    ok = (uint8_t)(ok & mcp23017_write_reg(&s_btn, MCP_GPPUB, 0xFFu));
    if (!ok) {
        link_error_raise(LINK_ERR_I2C_BUS);
    }
    return ok;
}

static uint8_t pressed(uint8_t raw, uint8_t bit)
{
    uint8_t lvl = (raw >> bit) & 1u;
    return (lvl == BTN_PRESSED_LEVEL) ? 1u : 0u;
}

uint8_t buttons_poll(buttons_state_t *out)
{
    uint8_t a = 0, b = 0;
    if (!mcp23017_read(&s_btn, &a, &b)) {
        link_error_raise(LINK_ERR_I2C_BUS);
        return 0;
    }
    out->raw_a = a;
    out->raw_b = b;
    /* GPA: RR dn/up, RL dn/up, FR dn/up, FL dn/up (bits 0..7) */
    out->dn_rr = pressed(a, 0);
    out->up_rr = pressed(a, 1);
    out->dn_rl = pressed(a, 2);
    out->up_rl = pressed(a, 3);
    out->dn_fr = pressed(a, 4);
    out->up_fr = pressed(a, 5);
    out->dn_fl = pressed(a, 6);
    out->up_fl = pressed(a, 7);
    /* GPB: FAX up/dn, RAX up/dn, ALL up/dn */
    out->up_fax = pressed(b, 0);
    out->dn_fax = pressed(b, 1);
    out->up_rax = pressed(b, 2);
    out->dn_rax = pressed(b, 3);
    out->up_all = pressed(b, 4);
    out->dn_all = pressed(b, 5);
    return 1;
}
