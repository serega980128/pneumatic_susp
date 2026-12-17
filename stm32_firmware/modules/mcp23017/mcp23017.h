#ifndef MCP23017_H
#define MCP23017_H

#include <stdint.h>

/* BANK=0 register map */
#define MCP_IODIRA  (0x00u)
#define MCP_IODIRB  (0x01u)
#define MCP_GPPUA   (0x0Cu)
#define MCP_GPPUB   (0x0Du)
#define MCP_GPIOA   (0x12u)
#define MCP_GPIOB   (0x13u)
#define MCP_OLATA   (0x14u)
#define MCP_OLATB   (0x15u)

typedef struct {
    uint8_t addr;
    uint8_t olat_a;
    uint8_t olat_b;
} mcp23017_t;

uint8_t mcp23017_init(mcp23017_t *dev, uint8_t addr, uint8_t iodira, uint8_t iodirb);
uint8_t mcp23017_read(mcp23017_t *dev, uint8_t *port_a, uint8_t *port_b);
uint8_t mcp23017_flush(mcp23017_t *dev);
uint8_t mcp23017_write_reg(mcp23017_t *dev, uint8_t reg, uint8_t val);

#endif
