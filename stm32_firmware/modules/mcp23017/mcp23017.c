#include "mcp23017.h"
#include "i2c3.h"

uint8_t mcp23017_write_reg(mcp23017_t *dev, uint8_t reg, uint8_t val)
{
    return i2c3_write_reg(dev->addr, reg, val);
}

uint8_t mcp23017_init(mcp23017_t *dev, uint8_t addr, uint8_t iodira, uint8_t iodirb)
{
    dev->addr = addr;
    dev->olat_a = 0;
    dev->olat_b = 0;
    uint8_t ok = 1;
    ok = (uint8_t)(ok & mcp23017_write_reg(dev, MCP_IODIRA, iodira));
    ok = (uint8_t)(ok & mcp23017_write_reg(dev, MCP_IODIRB, iodirb));
    ok = (uint8_t)(ok & mcp23017_write_reg(dev, MCP_OLATA, 0));
    ok = (uint8_t)(ok & mcp23017_write_reg(dev, MCP_OLATB, 0));
    return ok;
}

uint8_t mcp23017_read(mcp23017_t *dev, uint8_t *port_a, uint8_t *port_b)
{
    uint8_t buf[2];
    if (!i2c3_read_regs(dev->addr, MCP_GPIOA, buf, 2)) {
        return 0;
    }
    *port_a = buf[0];
    *port_b = buf[1];
    return 1;
}

uint8_t mcp23017_flush(mcp23017_t *dev)
{
    const uint8_t buf[3] = { MCP_OLATA, dev->olat_a, dev->olat_b };
    return i2c3_write(dev->addr, buf, 3); /* OLATA auto-increments to OLATB */
}
