#ifndef I2C3_H
#define I2C3_H

#include <stdint.h>

void i2c3_init(void);
/* returns 1 on success, 0 on NACK/timeout */
uint8_t i2c3_write(uint8_t addr7, const uint8_t *data, uint8_t len);
uint8_t i2c3_read(uint8_t addr7, uint8_t *data, uint8_t len);
uint8_t i2c3_write_reg(uint8_t addr7, uint8_t reg, uint8_t val);
uint8_t i2c3_read_regs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len);

#endif
