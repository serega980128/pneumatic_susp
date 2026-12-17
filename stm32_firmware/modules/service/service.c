#include "service.h"

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_AHB2ENR  REG32(0x4002104Cu)
#define GPIOA_MODER  REG32(0x48000000u + 0x00u)
#define GPIOA_PUPDR  REG32(0x48000000u + 0x0Cu)
#define GPIOA_IDR    REG32(0x48000000u + 0x10u)
#define PA3_SHIFT    (3u << 6)

#define DEBOUNCE_MS 50u

static uint8_t s_active;
static uint8_t s_candidate;
static uint32_t s_since_ms;

static uint8_t pa3_active(void)
{
    return ((GPIOA_IDR >> 3) & 1u) ? 0u : 1u; /* low = DIP closed to GND */
}

void service_init(void)
{
    RCC_AHB2ENR |= (1u << 0); /* GPIOA clock */
    GPIOA_MODER &= ~PA3_SHIFT; /* PA3 input */
    GPIOA_PUPDR = (GPIOA_PUPDR & ~PA3_SHIFT) | PA3_SHIFT; /* pull-up */
    s_active = pa3_active();
    s_candidate = s_active;
    s_since_ms = 0;
}

void service_poll(uint32_t now_ms)
{
    uint8_t now = pa3_active();
    if (now != s_candidate) {
        s_candidate = now;
        s_since_ms = now_ms;
    } else if (s_candidate != s_active && (uint32_t)(now_ms - s_since_ms) >= DEBOUNCE_MS) {
        s_active = s_candidate;
    }
}

uint8_t service_active(void)
{
    return s_active;
}
