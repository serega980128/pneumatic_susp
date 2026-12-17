#include "i2c3.h"

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define GPIOC_MODER   REG32(0x48000800u + 0x00u)
#define GPIOC_OTYPER  REG32(0x48000800u + 0x04u)
#define GPIOC_OSPEEDR REG32(0x48000800u + 0x08u)
#define GPIOC_PUPDR   REG32(0x48000800u + 0x0Cu)
#define GPIOC_IDR     REG32(0x48000810u)
#define GPIOC_BSRR    REG32(0x48000800u + 0x18u)

#define SCL_PIN 8u
#define SDA_PIN 9u

/* Software I2C (open-drain GPIO bit-bang, ~20-25 kHz).
   The hardware I2C3 peripheral wedged in BUSY on this board (START never
   completed despite valid TIMINGR) - bit-bang is deterministic and fast
   enough for expander/IMU polling. Keep API identical. */

static void bb_delay(void)
{
    for (volatile int i = 0; i < 60; i++) {
    }
}

static void scl_lo(void) { GPIOC_BSRR = (1u << (SCL_PIN + 16u)); }
static void scl_hi(void) { GPIOC_BSRR = (1u << SCL_PIN); }
static void sda_lo(void) { GPIOC_BSRR = (1u << (SDA_PIN + 16u)); }
static void sda_hi(void) { GPIOC_BSRR = (1u << SDA_PIN); }

static uint8_t scl_rd(void) { return (uint8_t)((GPIOC_IDR >> SCL_PIN) & 1u); }
static uint8_t sda_rd(void) { return (uint8_t)((GPIOC_IDR >> SDA_PIN) & 1u); }

static uint8_t wait_scl_hi(void)
{
    uint32_t t = 5000u; /* ~2-3 ms: slaves here do not stretch long */
    while (scl_rd() == 0u) {
        if (--t == 0u) {
            return 0;
        }
    }
    return 1;
}

static void bus_recover(void)
{
    /* 9 SCL pulses + STOP: resets wedged slave state machines */
    sda_hi();
    for (int i = 0; i < 9; i++) {
        scl_lo();
        bb_delay();
        scl_hi();
        bb_delay();
    }
    sda_lo();
    bb_delay();
    scl_hi();
    bb_delay();
    sda_hi();
    bb_delay();
}

static void bus_clear(void)
{
    sda_hi();
    scl_hi();
    bb_delay();
    for (int i = 0; i < 9; i++) {
        scl_lo();
        bb_delay();
        scl_hi();
        bb_delay();
    }
    /* STOP */
    sda_lo();
    bb_delay();
    scl_hi();
    bb_delay();
    sda_hi();
    bb_delay();
}

void i2c3_init(void)
{
    RCC_AHB2ENR |= (1u << 2); /* GPIOC clock */
    /* PC8 SCL / PC9 SDA: outputs, open-drain, pull-up, very high speed */
    GPIOC_MODER   = (GPIOC_MODER & ~((3u << 16) | (3u << 18))) | ((1u << 16) | (1u << 18));
    GPIOC_OTYPER |= ((1u << SCL_PIN) | (1u << SDA_PIN));
    GPIOC_OSPEEDR |= ((3u << 16) | (3u << 18));
    GPIOC_PUPDR   = (GPIOC_PUPDR & ~((3u << 16) | (3u << 18))) | ((1u << 16) | (1u << 18));
    scl_hi();
    sda_hi();
    bus_clear();
}

static void i2c_start(void)
{
    sda_hi();
    scl_hi();
    bb_delay();
    sda_lo();
    bb_delay();
    scl_lo();
    bb_delay();
}

static void i2c_stop(void)
{
    sda_lo();
    bb_delay();
    scl_hi();
    bb_delay();
    sda_hi();
    bb_delay();
}

static uint8_t write_byte(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 1u) {
            sda_hi();
        } else {
            sda_lo();
        }
        bb_delay();
        scl_hi();
        if (!wait_scl_hi()) {
            return 0;
        }
        bb_delay();
        scl_lo();
        bb_delay();
    }
    sda_hi();
    scl_hi();
    bb_delay();
    uint8_t ack = (sda_rd() == 0u) ? 1u : 0u;
    scl_lo();
    bb_delay();
    return ack;
}

static uint8_t read_byte(uint8_t ack)
{
    uint8_t v = 0;
    sda_hi();
    for (int i = 0; i < 8; i++) {
        scl_lo();
        bb_delay();
        scl_hi();
        if (!wait_scl_hi()) {
            return 0;
        }
        bb_delay();
        v = (uint8_t)((v << 1) | sda_rd());
        scl_lo();
        bb_delay();
    }
    if (ack) {
        sda_lo();
    } else {
        sda_hi();
    }
    bb_delay();
    scl_hi();
    bb_delay();
    scl_lo();
    sda_hi();
    bb_delay();
    return v;
}

uint8_t i2c3_write(uint8_t addr7, const uint8_t *data, uint8_t len)
{
    if (len == 0u) {
        return 0;
    }
    i2c_start();
    if (!write_byte((uint8_t)(addr7 << 1))) {
        bus_recover();
        return 0;
    }
    for (uint8_t i = 0; i < len; i++) {
        if (!write_byte(data[i])) {
            bus_recover();
            return 0;
        }
    }
    i2c_stop();
    return 1;
}

uint8_t i2c3_read(uint8_t addr7, uint8_t *data, uint8_t len)
{
    if (len == 0u) {
        return 0;
    }
    i2c_start();
    if (!write_byte((uint8_t)((addr7 << 1) | 1u))) {
        bus_recover();
        return 0;
    }
    for (uint8_t i = 0; i < len; i++) {
        data[i] = read_byte((uint8_t)(i + 1u < len));
    }
    i2c_stop();
    return 1;
}

uint8_t i2c3_write_reg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c3_write(addr7, buf, 2);
}

uint8_t i2c3_read_regs(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len)
{
    if (!i2c3_write(addr7, &reg, 1)) {
        return 0;
    }
    return i2c3_read(addr7, data, len);
}
