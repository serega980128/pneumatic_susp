#include "buzzer.h"
#include "link.h"

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define RCC_APB1ENR1  REG32(0x40021058u)
#define GPIOA_MODER   REG32(0x48000000u + 0x00u)
#define GPIOA_OTYPER  REG32(0x48000000u + 0x04u)
#define GPIOA_OSPEEDR REG32(0x48000000u + 0x08u)
#define GPIOA_PUPDR   REG32(0x48000000u + 0x0Cu)
#define GPIOA_BSRR    REG32(0x48000000u + 0x18u)

#define TIM6_BASE     (0x40001000u)
#define TIM6_CR1      REG32(TIM6_BASE + 0x00u)
#define TIM6_DIER     REG32(TIM6_BASE + 0x0Cu)
#define TIM6_SR       REG32(TIM6_BASE + 0x10u)
#define TIM6_PSC      REG32(TIM6_BASE + 0x28u)
#define TIM6_ARR      REG32(TIM6_BASE + 0x2Cu)
#define TIM6_DAC_IRQn (54) /* G431 hardware IRQ; startup table fixed to match */

#define BZ_PIN 10u
#define BZ_TTL_MS 3000u
/* FBMT9055-5V is a PASSIVE magnetic transducer (measured coil ~35 Ohm):
 * needs ~2.7 kHz square excitation, DC only clicks it. TIM6 toggles PA10
 * at 2*2700 Hz update rate -> 2700 Hz square into the BSS138 gate.
 * PCLK1 = 16 MHz (HSI, prescaler /1): ARR = 16e6/5400 - 1 = 2962. */
#define BZ_ARR 2338u
#define BZ_FREQ_DEFAULT_HZ 3420u /* fixed tone (owner-tuned 2026-12-15) */

static uint8_t s_on;
static uint8_t s_phase;
static uint32_t s_off_at_ms;
static uint16_t s_freq_hz = BZ_FREQ_DEFAULT_HZ;

/* F1: error chime pattern — 3 beeps on new LINK_ERR_* bits (manual tone wins) */
#define BZ_PAT_ON_MS   120u
#define BZ_PAT_OFF_MS  140u
#define BZ_PAT_BEEPS   3u
static uint32_t s_err_last;
static uint8_t s_pat_phase; /* 0=idle, 1=on, 2=off, 3=on, 4=off, 5=on, 6=done */
static uint32_t s_pat_next_ms;

static void bz_tone_start(void)
{
    s_phase = 0;
    TIM6_CR1 &= ~1u; /* stop counter while ARR updates */
    uint32_t arr = 16000000u / (2u * (uint32_t)s_freq_hz);
    TIM6_ARR = (arr > 0u) ? (arr - 1u) : 0u;
    TIM6_DIER |= (1u << 0); /* UIE */
    TIM6_CR1 |= 1u;         /* CEN */
}

static void bz_tone_stop(void)
{
    TIM6_CR1 &= ~1u;
    TIM6_DIER &= ~(1u << 0);
    GPIOA_BSRR = (1u << (BZ_PIN + 16u));
}

void TIM6_DAC_IRQHandler(void)
{
    if ((TIM6_SR & 1u) != 0u) {
        TIM6_SR &= ~1u; /* UIF rc_w0 */
        s_phase = (uint8_t)(s_phase ^ 1u);
        GPIOA_BSRR = s_phase ? (1u << BZ_PIN) : (1u << (BZ_PIN + 16u));
    }
}

void buzzer_init(void)
{
    RCC_AHB2ENR |= (1u << 0); /* GPIOA clock */
    GPIOA_MODER   = (GPIOA_MODER & ~(3u << (BZ_PIN * 2u))) | (1u << (BZ_PIN * 2u));
    GPIOA_OTYPER &= ~(1u << BZ_PIN);
    GPIOA_OSPEEDR |= (1u << (BZ_PIN * 2u));
    GPIOA_PUPDR  &= ~(3u << (BZ_PIN * 2u));
    GPIOA_BSRR = (1u << (BZ_PIN + 16u));

    RCC_APB1ENR1 |= (1u << 4); /* TIM6 clock */
    TIM6_CR1 = 0;
    TIM6_PSC = 0;
    TIM6_ARR = BZ_ARR;
    TIM6_DIER = 0;
    *(volatile uint8_t *)0xE000E436u = 0x50u; /* IRQ54 priority 5 */
    *(volatile uint32_t *)0xE000E104u |= (1u << 22); /* NVIC ISER1 bit22 (54-32) */

    s_on = 0;
    s_off_at_ms = 0;
}

void buzzer_set(uint8_t on)
{
    buzzer_set_tone(on, 0);
}

void buzzer_set_tone(uint8_t on, uint16_t freq_hz)
{
    if (freq_hz >= 500u && freq_hz <= 8000u) {
        s_freq_hz = freq_hz;
    }
    s_pat_phase = 0; /* manual tone cancels error pattern */
    s_on = on ? 1u : 0u;
    if (s_on) {
        bz_tone_start();
        s_off_at_ms = link_uptime_ms() + BZ_TTL_MS;
    } else {
        bz_tone_stop();
    }
}

uint8_t buzzer_is_on(void)
{
    return s_on;
}

void buzzer_poll(void)
{
    uint32_t now = link_uptime_ms();
    if (s_on && (int32_t)(now - s_off_at_ms) >= 0) {
        s_on = 0;
        bz_tone_stop();
    }

    /* New error bit -> 3-beep chime. */
    uint32_t em = link_error_mask();
    uint32_t new_bits = em & ~s_err_last;
    s_err_last = em;
    if (new_bits != 0u && !s_on && s_pat_phase == 0u) {
        s_pat_phase = 1u;
        bz_tone_start();
        s_pat_next_ms = now + BZ_PAT_ON_MS;
    }
    if (s_pat_phase != 0u && !s_on) {
        if ((int32_t)(now - s_pat_next_ms) >= 0) {
            if ((s_pat_phase & 1u) != 0u) { /* was ON -> go OFF */
                bz_tone_stop();
                s_pat_phase++;
                s_pat_next_ms = now + BZ_PAT_OFF_MS;
                if (s_pat_phase >= (uint8_t)(BZ_PAT_BEEPS * 2u)) {
                    s_pat_phase = 0u;
                }
            } else { /* was OFF -> next beep */
                bz_tone_start();
                s_pat_phase++;
                s_pat_next_ms = now + BZ_PAT_ON_MS;
            }
        }
    }
}
