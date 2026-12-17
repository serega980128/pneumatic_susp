#include "led.h"
#include "delay.h"
#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define GPIOC_BASE    0x48000800u
#define GPIOC_MODER   REG32(GPIOC_BASE + 0x00u)
#define GPIOC_OTYPER  REG32(GPIOC_BASE + 0x04u)
#define GPIOC_OSPEEDR REG32(GPIOC_BASE + 0x08u)
#define GPIOC_PUPDR   REG32(GPIOC_BASE + 0x0Cu)
#define GPIOC_ODR     REG32(GPIOC_BASE + 0x14u)
#define GPIOC_BSRR    REG32(GPIOC_BASE + 0x18u)

#define GPIOA_BASE    0x48000000u
#define GPIOA_MODER   REG32(GPIOA_BASE + 0x00u)
#define GPIOA_OTYPER  REG32(GPIOA_BASE + 0x04u)
#define GPIOA_OSPEEDR REG32(GPIOA_BASE + 0x08u)
#define GPIOA_PUPDR   REG32(GPIOA_BASE + 0x0Cu)
#define GPIOA_BSRR    REG32(GPIOA_BASE + 0x18u)

#define LED_PIN       6u
#define LED3_PIN      5u
#define LED4_PIN      6u
#define LED1_PIN      4u
#define LED2_PIN      7u

void led_init(void)
{
    RCC_AHB2ENR |= (1u << 2);   /* GPIOC clock */
    RCC_AHB2ENR |= (1u << 0);   /* GPIOA clock */
    GPIOC_MODER   = (GPIOC_MODER & ~(3u << (LED_PIN * 2u))) | (1u << (LED_PIN * 2u));
    GPIOC_OTYPER &= ~(1u << LED_PIN);
    GPIOC_OSPEEDR |= (1u << (LED_PIN * 2u));
    GPIOC_PUPDR  &= ~(3u << (LED_PIN * 2u));

    /* LED3/PA5 ready lamp: plain output, off by default */
    GPIOA_MODER   = (GPIOA_MODER & ~(3u << (LED3_PIN * 2u))) | (1u << (LED3_PIN * 2u));
    GPIOA_OTYPER &= ~(1u << LED3_PIN);
    GPIOA_OSPEEDR |= (1u << (LED3_PIN * 2u));
    GPIOA_PUPDR  &= ~(3u << (LED3_PIN * 2u));
    GPIOA_BSRR = (1u << (LED3_PIN + 16u));

    /* LED4/PA6 error lamp: plain output, off by default */
    GPIOA_MODER   = (GPIOA_MODER & ~(3u << (LED4_PIN * 2u))) | (1u << (LED4_PIN * 2u));
    GPIOA_OTYPER &= ~(1u << LED4_PIN);
    GPIOA_OSPEEDR |= (1u << (LED4_PIN * 2u));
    GPIOA_PUPDR  &= ~(3u << (LED4_PIN * 2u));
    GPIOA_BSRR = (1u << (LED4_PIN + 16u));

    /* LED1/PA4 compr_heat: plain output (TEMP: button-activity on bench) */
    GPIOA_MODER   = (GPIOA_MODER & ~(3u << (LED1_PIN * 2u))) | (1u << (LED1_PIN * 2u));
    GPIOA_OTYPER &= ~(1u << LED1_PIN);
    GPIOA_OSPEEDR |= (1u << (LED1_PIN * 2u));
    GPIOA_PUPDR  &= ~(3u << (LED1_PIN * 2u));
    GPIOA_BSRR = (1u << (LED1_PIN + 16u));

    /* LED2/PA7 service lamp: plain output, off by default */
    GPIOA_MODER   = (GPIOA_MODER & ~(3u << (LED2_PIN * 2u))) | (1u << (LED2_PIN * 2u));
    GPIOA_OTYPER &= ~(1u << LED2_PIN);
    GPIOA_OSPEEDR |= (1u << (LED2_PIN * 2u));
    GPIOA_PUPDR  &= ~(3u << (LED2_PIN * 2u));
    GPIOA_BSRR = (1u << (LED2_PIN + 16u));
}

void led_ready_set(uint8_t on)
{
    GPIOA_BSRR = on ? (1u << LED3_PIN) : (1u << (LED3_PIN + 16u));
}

void led_error_set(uint8_t on)
{
    GPIOA_BSRR = on ? (1u << LED4_PIN) : (1u << (LED4_PIN + 16u));
}

void led_compr_heat_set(uint8_t on)
{
    GPIOA_BSRR = on ? (1u << LED1_PIN) : (1u << (LED1_PIN + 16u));
}

void led_service_set(uint8_t on)
{
    GPIOA_BSRR = on ? (1u << LED2_PIN) : (1u << (LED2_PIN + 16u));
}

void led_lamp_test(void)
{
    led_ready_set(1u);
    led_error_set(1u);
    led_compr_heat_set(1u);
    led_service_set(1u);
    GPIOC_BSRR = (1u << LED_PIN); /* heartbeat LED5 on too */
    delay_ms(300);
    led_ready_set(0u);
    led_error_set(0u);
    led_compr_heat_set(0u);
    led_service_set(0u);
    GPIOC_BSRR = (1u << (LED_PIN + 16u));
}

void led_toggle(void)
{
    if ((GPIOC_ODR & (1u << LED_PIN)) != 0u) {
        GPIOC_BSRR = (1u << (LED_PIN + 16u));
    } else {
        GPIOC_BSRR = (1u << LED_PIN);
    }
}
