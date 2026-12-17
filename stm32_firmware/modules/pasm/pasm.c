#include "pasm.h"
#include "power.h"
#include "settings.h"
#include <stddef.h>

/* TIM1 on APB2: 16 MHz HSI / (PSC+1) / (ARR+1) = 200 Hz -> PSC=99, ARR=799.
 * Recompute when SYSCLK changes (HSE/PLL phase: keep 200 Hz by PSC/ARR). */
#define TIM1_BASE      (0x40012C00u)
#define TIM_CR1        (*(volatile uint32_t *)(TIM1_BASE + 0x00u))
#define TIM_CR2        (*(volatile uint32_t *)(TIM1_BASE + 0x04u))
#define TIM_CCMR1      (*(volatile uint32_t *)(TIM1_BASE + 0x18u))
#define TIM_CCMR2      (*(volatile uint32_t *)(TIM1_BASE + 0x1Cu))
#define TIM_CCER       (*(volatile uint32_t *)(TIM1_BASE + 0x20u))
#define TIM_PSC        (*(volatile uint32_t *)(TIM1_BASE + 0x28u))
#define TIM_ARR        (*(volatile uint32_t *)(TIM1_BASE + 0x2Cu))
#define TIM_CCR1       (*(volatile uint32_t *)(TIM1_BASE + 0x34u))
#define TIM_CCR2       (*(volatile uint32_t *)(TIM1_BASE + 0x38u))
#define TIM_CCR3       (*(volatile uint32_t *)(TIM1_BASE + 0x3Cu))
#define TIM_CCR4       (*(volatile uint32_t *)(TIM1_BASE + 0x40u))
#define TIM_BDTR       (*(volatile uint32_t *)(TIM1_BASE + 0x44u))
#define TIM_EGR        (*(volatile uint32_t *)(TIM1_BASE + 0x14u))

#define RCC_APB2ENR    (*(volatile uint32_t *)0x40021060u)
#define RCC_AHB2ENR    (*(volatile uint32_t *)0x4002104Cu)
#define GPIOC_BASE     (0x48000800u)
#define GPIOC_MODER    (*(volatile uint32_t *)(GPIOC_BASE + 0x00u))
#define GPIOC_AFR0     (*(volatile uint32_t *)(GPIOC_BASE + 0x20u))
#define GPIOC_OSPEEDR  (*(volatile uint32_t *)(GPIOC_BASE + 0x08u))

#define PASM_ARR       (799u)

/* Engine-running detection: Vcar >= 13.3 V sustained for 2 s (pre-CAN). */
#define VCAR_ENGINE_MV      (13300u)
#define VCAR_ENGINE_HOLD_MS (2000u)

/* Vcar compensation reference: duty_eff = duty * 14.0 / Vcar (clamped 0..100). */
#define VCAR_REF_MV         (14000u)

static uint8_t s_duty[4];
static uint8_t s_engine_running;
static uint32_t s_engine_since_ms;

static volatile uint32_t *ccr_of(uint8_t corner)
{
    switch (corner) {
    case 0: return &TIM_CCR1;
    case 1: return &TIM_CCR2;
    case 2: return &TIM_CCR3;
    default: return &TIM_CCR4;
    }
}

static uint8_t pasm_compute_duty(uint8_t corner, uint8_t duty_pct, uint16_t vcar_mv)
{
    (void)corner;
    if (vcar_mv == 0u) {
        return duty_pct; /* fallback: no compensation */
    }
    uint32_t eff = ((uint32_t)duty_pct * VCAR_REF_MV + vcar_mv / 2u) / vcar_mv;
    if (eff > 100u) {
        eff = 100u;
    }
    return (uint8_t)eff;
}

static void pasm_apply_duty(uint8_t corner, uint8_t duty_pct);

void pasm_init(void)
{
    RCC_AHB2ENR |= (1u << 2);   /* GPIOC clock */
    RCC_APB2ENR |= (1u << 11);  /* TIM1 clock */
    for (uint8_t i = 0; i < 4u; i++) {
        GPIOC_MODER = (GPIOC_MODER & ~(3u << (2u * i))) | (2u << (2u * i)); /* AF */
        GPIOC_AFR0 &= ~(0xFu << (4u * i));
        GPIOC_AFR0 |= (2u << (4u * i)); /* PC0..3 TIM1_CH1..4 = AF2 */
        GPIOC_OSPEEDR |= (3u << (2u * i));
        s_duty[i] = 0;
    }
    TIM_CR1 = 0;
    TIM_PSC = 99u;
    TIM_ARR = PASM_ARR;
    TIM_CCMR1 = (1u << 3) | (1u << 11);  /* OC1PE + OC2PE, PWM mode 1 (110) */
    TIM_CCMR1 |= (6u << 4) | (6u << 12);
    TIM_CCMR2 = (1u << 3) | (1u << 11);
    TIM_CCMR2 |= (6u << 4) | (6u << 12);
    TIM_CCR1 = 0;
    TIM_CCR2 = 0;
    TIM_CCR3 = 0;
    TIM_CCR4 = 0;
    TIM_CCER = 0x1111u;    /* CC1E..CC4E */
    TIM_BDTR = (1u << 15); /* MOE: main output enable (advanced timer) */
    TIM_EGR = 1u;          /* UG: load shadow registers */
    TIM_CR1 = (1u << 7) | 1u; /* ARPE + CEN (counter enable!) */
    power_pasm_set(0);
    s_engine_running = 0;
    s_engine_since_ms = 0;
}

void pasm_set_duty(uint8_t corner, uint8_t duty_pct)
{
    if (corner >= 4u) {
        return;
    }
    if (duty_pct > 100u) {
        duty_pct = 100u;
    }
    s_duty[corner] = duty_pct;
    pasm_apply_duty(corner, duty_pct);
}

void pasm_set_duty_from_profile(uint8_t profile)
{
    if (profile > 3u) {
        return;
    }
    const settings_t *st = settings_get();
    for (uint8_t c = 0; c < 4u; c++) {
        s_duty[c] = (uint8_t)st->prof_pasm_duty[profile][c];
    }
    /* Apply all with current Vcar compensation */
    for (uint8_t c = 0; c < 4u; c++) {
        pasm_apply_duty(c, s_duty[c]);
    }
}

static void pasm_apply_duty(uint8_t corner, uint8_t duty_pct)
{
    /* Vcar compensation */
    extern uint16_t g_vcar_mv;
    uint8_t eff_duty = pasm_compute_duty(corner, duty_pct, g_vcar_mv);
    *ccr_of(corner) = ((uint32_t)eff_duty * (PASM_ARR + 1u)) / 100u;

    /* Engine-running power policy: PC4 on only when engine detected. */
    uint8_t any = 0;
    for (uint8_t i = 0; i < 4u; i++) {
        any |= s_duty[i];
    }
    if (any && s_engine_running) {
        power_pasm_set(1u);
    } else {
        power_pasm_set(0u);
    }
}

void pasm_poll(uint32_t now_ms)
{
    /* Engine-running detection: Vcar >= 13.3 V for 2 s. */
    extern uint16_t g_vcar_mv;
    if (!s_engine_running) {
        if (g_vcar_mv >= VCAR_ENGINE_MV) {
            if (s_engine_since_ms == 0u) {
                s_engine_since_ms = now_ms;
            } else if ((uint32_t)(now_ms - s_engine_since_ms) >= VCAR_ENGINE_HOLD_MS) {
                s_engine_running = 1;
            }
        } else {
            s_engine_since_ms = 0u;
        }
    } else {
        if (g_vcar_mv < VCAR_ENGINE_MV) {
            s_engine_running = 0;
            s_engine_since_ms = 0u;
            power_pasm_set(0u);
        }
    }

    /* Re-apply compensation on Vcar change (ramp handled by caller if needed). */
    for (uint8_t c = 0; c < 4u; c++) {
        if (s_duty[c] != 0u) {
            pasm_apply_duty(c, s_duty[c]);
        }
    }
}

uint8_t pasm_duty(uint8_t corner)
{
    return (corner < 4u) ? s_duty[corner] : 0u;
}

uint8_t pasm_engine_running(void)
{
    return s_engine_running;
}