#include "power.h"
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define GPIOC_MODER   REG32(0x48000800u + 0x00u)
#define GPIOC_OTYPER  REG32(0x48000800u + 0x04u)
#define GPIOC_OSPEEDR REG32(0x48000800u + 0x08u)
#define GPIOC_PUPDR   REG32(0x48000800u + 0x0Cu)
#define GPIOC_BSRR    REG32(0x48000800u + 0x18u)

#define PIN_PASM      4u
#define PIN_VALVES    5u

void power_init(void)
{
    RCC_AHB2ENR |= (1u << 2); /* GPIOC clock */
    GPIOC_MODER   = (GPIOC_MODER & ~((3u << 8) | (3u << 10))) | ((1u << 8) | (1u << 10));
    GPIOC_OTYPER &= ~((1u << PIN_PASM) | (1u << PIN_VALVES));
    GPIOC_OSPEEDR |= ((1u << 8) | (1u << 10));
    GPIOC_PUPDR  &= ~((3u << 8) | (3u << 10));
    power_pasm_set(0);
    power_valves_set(0);
}

void power_pasm_set(uint8_t on)
{
    GPIOC_BSRR = on ? (1u << PIN_PASM) : (1u << (PIN_PASM + 16u));
}

void power_valves_set(uint8_t on)
{
    GPIOC_BSRR = on ? (1u << PIN_VALVES) : (1u << (PIN_VALVES + 16u));
}
