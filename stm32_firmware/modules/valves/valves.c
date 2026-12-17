#include "valves.h"
#include "compressor.h"
#include "link.h"
#include "mcp23017.h"
#include "settings.h"
#include <stddef.h>

/* GPA bits: FL up0 dn1, FR up2 dn3, RL up4 dn5, RR up6 dn7
   GPB bits: 1=EXIT_AIR_EXTERNAL, 2=COMPRESSOR_ON, 3=EXIT_AIR_VAG (0=reserved) */
#define VALVES_ADDR 0x21u
#define REMOTE_TTL_MS 3000u

/* Peak&hold PWM on PC5 (TIM3_CH2) for BTS6143D U10 high-side rail.
 * T_pull = 100 ms at 100% duty to pull in solenoid, then D_hold = 30% to hold.
 * Any new valve ON-front re-triggers T_pull at 100%. */
#define PWM_BASE      (0x40000400u)  /* TIM3 */
#define PWM_CR1       (*(volatile uint32_t *)(PWM_BASE + 0x00u))
#define PWM_CCMR1     (*(volatile uint32_t *)(PWM_BASE + 0x18u))
#define PWM_CCER      (*(volatile uint32_t *)(PWM_BASE + 0x20u))
#define PWM_PSC       (*(volatile uint32_t *)(PWM_BASE + 0x28u))
#define PWM_ARR       (*(volatile uint32_t *)(PWM_BASE + 0x2Cu))
#define PWM_CCR2      (*(volatile uint32_t *)(PWM_BASE + 0x38u))
#define PWM_EGR       (*(volatile uint32_t *)(PWM_BASE + 0x14u))

#define RCC_APB1ENR1  (*(volatile uint32_t *)0x40021058u)
#define RCC_AHB2ENR   (*(volatile uint32_t *)0x4002104Cu)
#define GPIOC_BASE    (0x48000800u)
#define GPIOC_MODER   (*(volatile uint32_t *)(GPIOC_BASE + 0x00u))
#define GPIOC_AFR0    (*(volatile uint32_t *)(GPIOC_BASE + 0x20u))

#define PWM_FREQ_HZ   (1000u)    /* 1 kHz PWM for solenoid hold */
#define PWM_PSC_VAL   (15u)      /* 16 MHz / (15+1) = 1 MHz tick */
#define PWM_ARR_VAL   (999u)     /* 1 MHz / (999+1) = 1 kHz */
#define PWM_PULL_DUTY (1000u)    /* 100% (ARR+1) */
#define PWM_HOLD_DUTY (300u)     /* ~30% hold */

#define T_PULL_MS     (100u)     /* 100 ms pull-in window */

static mcp23017_t s_valves;
static uint8_t s_panel_a;
static uint8_t s_panel_b;
static uint8_t s_ctrl_a;         /* auto-control GPA shadow (corner bits only) */
static uint8_t s_remote_a;
static uint8_t s_remote_b;
static uint32_t s_remote_until_ms;
static uint8_t s_eff_a;
static uint8_t s_eff_b;
static uint8_t s_last_a;
static uint8_t s_last_b;
static int s_written_valid;

/* VAG mode state */
static uint8_t s_vag_valves;     /* bitmask of active VAG valves */
static uint32_t s_pull_until_ms; /* peak&hold pull-in timer */
static uint8_t s_rail_on;        /* PC5 rail state */

/* VAG logical-to-physical mapping (user's wiring 2026-12-17):
 * FL_FILL -> GPA0 (UP_FL)
 * FR_FILL -> GPA2 (UP_FR)
 * RL_FILL -> GPA4 (UP_RL)
 * RR_FILL -> GPA6 (UP_RR)
 * RECV_FILL -> GPB3 (EXIT_AIR_VAG = EAV)
 * COMP_A -> GPB0 (RESERVED)
 * DUMP_B -> GPB1 (EXIT_AIR_EXTERNAL = EAE) */
static uint8_t vag_to_phys_a(vag_valve_t v)
{
    switch (v) {
    case VAG_VALVE_FL_FILL:   return 0u;  /* GPA0 */
    case VAG_VALVE_FR_FILL:   return 2u;  /* GPA2 */
    case VAG_VALVE_RL_FILL:   return 4u;  /* GPA4 */
    case VAG_VALVE_RR_FILL:   return 6u;  /* GPA6 */
    default: return 0xFFu; /* not on GPA */
    }
}

static uint8_t vag_to_phys_b(vag_valve_t v)
{
    switch (v) {
    case VAG_VALVE_RECV_FILL: return 3u;  /* GPB3 = EAV */
    case VAG_VALVE_COMP_A:    return 0u;  /* GPB0 = RESERVED */
    case VAG_VALVE_DUMP_B:    return 1u;  /* GPB1 = EAE */
    default: return 0xFFu; /* not on GPB */
    }
}

static void valves_flush(void)
{
    uint8_t ra = s_remote_a;
    uint8_t rb = s_remote_b;
    if ((int32_t)(link_uptime_ms() - s_remote_until_ms) >= 0) {
        ra = 0;
        rb = 0;
    }

    const settings_t *st = settings_get();
    uint8_t vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;

    uint8_t ea, eb;

    if (vag) {
        /* VAG mode: logical VAG valves mapped to physical outputs */
        ea = 0;
        eb = 0;
        /* Panel/remote buttons are ignored in VAG mode for corner valves;
         * only the auto-control (valves_ctrl_set via control.c) drives VAG valves. */
        for (int v = 0; v < 7; v++) {
            if (s_vag_valves & (1u << v)) {
                uint8_t pa = vag_to_phys_a((vag_valve_t)v);
                uint8_t pb = vag_to_phys_b((vag_valve_t)v);
                if (pa != 0xFFu) ea |= (1u << pa);
                if (pb != 0xFFu) eb |= (1u << pb);
            }
        }
        /* Compressor supervisor in VAG mode:
         * GPB0 (RESERVED) = compressor valve A (opens with permit)
         * GPB2 (COMPRESSOR_ON) = compressor permit (power relay)
         * GPB1 (EAE) = dump valve B (atmosphere) */
        eb &= (uint8_t)~0x07u; /* clear GPB0, GPB1, GPB2 */
        if (compressor_valve_a()) {
            eb |= 0x01u;  /* GPB0 = compressor valve A */
        }
        if (compressor_permit()) {
            eb |= 0x04u;  /* GPB2 = compressor permit */
        }
        if (((s_panel_b >> 3) & 1u) || compressor_dump()) {
            eb |= 0x02u;  /* GPB1 = dump valve B */
        }
    } else {
        /* Classic mode: direct GPA/GPB mapping */
        ea = (uint8_t)(s_panel_a | ra | s_ctrl_a);
        eb = (uint8_t)(s_panel_b | rb);
        /* F1: compressor supervisor owns GPB1 (valve A), GPB2 (permit) and the
         * supervisor part of GPB3 (unload dump OR manual exit-air-vag). */
        eb &= (uint8_t)~0x0Eu;
        if (compressor_valve_a()) {
            eb |= 0x02u;
        }
        if (compressor_permit()) {
            eb |= 0x04u;
        }
        if (((s_panel_b >> 3) & 1u) || compressor_dump()) {
            eb |= 0x08u;
        }
        /* Interlock: up+dn together -> both off */
        for (int c = 0; c < 4; c++) {
            uint8_t pair = (uint8_t)(ea & (3u << (2 * c)));
            if (pair == 3u) {
                ea &= (uint8_t)~(3u << (2 * c));
            }
        }
    }

    s_eff_a = ea;
    s_eff_b = eb;

    if (s_written_valid && ea == s_last_a && eb == s_last_b) {
        return; /* no change: skip I2C write */
    }
    s_last_a = ea;
    s_last_b = eb;
    s_written_valid = 1;
    s_valves.olat_a = ea;
    s_valves.olat_b = eb;
    (void)mcp23017_flush(&s_valves);
}

uint8_t valves_init(void)
{
    s_panel_a = 0;
    s_panel_b = 0;
    s_ctrl_a = 0;
    s_remote_a = 0;
    s_remote_b = 0;
    s_remote_until_ms = 0;
    s_eff_a = 0;
    s_eff_b = 0;
    s_vag_valves = 0;
    s_pull_until_ms = 0;
    s_rail_on = 0;
    valves_pwm_peak_hold_init();
    return mcp23017_init(&s_valves, VALVES_ADDR, 0x00u, 0x00u); /* all outputs, OLAT=0 */
}

static void set_bit(uint8_t *shadow, uint8_t bit, uint8_t on)
{
    if (on) {
        *shadow |= (uint8_t)(1u << bit);
    } else {
        *shadow &= (uint8_t)~(1u << bit);
    }
}

void valves_set(corner_t corner, uint8_t up, uint8_t dn)
{
    if (up && dn) {
        up = 0;
        dn = 0;
    }
    const settings_t *st = settings_get();
    if (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) {
        /* In VAG mode, panel buttons don't directly drive corners.
         * They go through control law (valves_ctrl_set) for coordination. */
        return;
    }
    uint8_t base = (uint8_t)corner * 2u;
    set_bit(&s_panel_a, base, up);
    set_bit(&s_panel_a, (uint8_t)(base + 1u), dn);
    valves_flush();
}

void valves_ctrl_set(corner_t corner, uint8_t up, uint8_t dn)
{
    if (up && dn) {
        up = 0;
        dn = 0;
    }
    const settings_t *st = settings_get();
    if (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) {
        /* VAG mode: map corner to VAG fill valve */
        vag_valve_t v;
        switch (corner) {
        case CORNER_FL: v = VAG_VALVE_FL_FILL; break;
        case CORNER_FR: v = VAG_VALVE_FR_FILL; break;
        case CORNER_RL: v = VAG_VALVE_RL_FILL; break;
        default:        v = VAG_VALVE_RR_FILL; break;
        }
        if (up) {
            s_vag_valves |= (1u << v);
            s_pull_until_ms = link_uptime_ms() + T_PULL_MS;
        } else if (dn) {
            /* In VAG, DN means dump -> open dump valve B */
            s_vag_valves |= (1u << VAG_VALVE_DUMP_B);
            s_pull_until_ms = link_uptime_ms() + T_PULL_MS;
        } else {
            s_vag_valves &= (uint8_t)~(1u << v);
        }
        valves_flush();
        return;
    }
    /* Classic mode */
    uint8_t base = (uint8_t)corner * 2u;
    set_bit(&s_ctrl_a, base, up);
    set_bit(&s_ctrl_a, (uint8_t)(base + 1u), dn);
    valves_flush();
}

void valves_apply_buttons(const buttons_state_t *b)
{
    const settings_t *st = settings_get();
    if (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) {
        /* In VAG mode, physical panel buttons mapped to VAG logical valves:
         * FAX/RAX (axle buttons) -> corner fill valves for that axle
         * ALL -> all four fill valves
         * DN -> dump valve B */
        uint8_t vag_mask = 0;
        if (b->up_fax) vag_mask |= (1u << VAG_VALVE_FL_FILL) | (1u << VAG_VALVE_FR_FILL);
        if (b->up_rax) vag_mask |= (1u << VAG_VALVE_RL_FILL) | (1u << VAG_VALVE_RR_FILL);
        if (b->up_all) vag_mask |= (1u << VAG_VALVE_FL_FILL) | (1u << VAG_VALVE_FR_FILL) |
                               (1u << VAG_VALVE_RL_FILL) | (1u << VAG_VALVE_RR_FILL);
        if (b->dn_fax) vag_mask |= (1u << VAG_VALVE_DUMP_B);
        if (b->dn_rax) vag_mask |= (1u << VAG_VALVE_DUMP_B);
        if (b->dn_all) vag_mask |= (1u << VAG_VALVE_DUMP_B);

        uint8_t changed = s_vag_valves ^ vag_mask;
        s_vag_valves = vag_mask;
        if (changed) {
            s_pull_until_ms = link_uptime_ms() + T_PULL_MS;
        }
        valves_flush();
        return;
    }
    /* Classic mode */
    valves_set(CORNER_FL, (uint8_t)(b->up_fl || b->up_fax || b->up_all),
               (uint8_t)(b->dn_fl || b->dn_fax || b->dn_all));
    valves_set(CORNER_FR, (uint8_t)(b->up_fr || b->up_fax || b->up_all),
               (uint8_t)(b->dn_fr || b->dn_fax || b->dn_all));
    valves_set(CORNER_RL, (uint8_t)(b->up_rl || b->up_rax || b->up_all),
               (uint8_t)(b->dn_rl || b->dn_rax || b->dn_all));
    valves_set(CORNER_RR, (uint8_t)(b->up_rr || b->up_rax || b->up_all),
               (uint8_t)(b->dn_rr || b->dn_rax || b->dn_all));
}

void valves_all_off(void)
{
    s_panel_a = 0;
    s_panel_b = 0;
    s_ctrl_a = 0;
    s_vag_valves = 0;
    valves_flush();
}

void valves_compressor_set(uint8_t on)
{
    /* Logical request only; the compressor supervisor drives GPB2 (permit). */
    compressor_request_set(on);
    valves_flush();
}

void valves_exit_air_external_set(uint8_t on)
{
    const settings_t *st = settings_get();
    if (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) {
        /* In VAG mode, this is compressor valve A (GPB1) - driven by supervisor */
        return;
    }
    set_bit(&s_panel_b, 1, on);
    valves_flush();
}

void valves_exit_air_vag_set(uint8_t on)
{
    set_bit(&s_panel_b, 3, on);
    valves_flush();
}

void valves_remote_set(uint8_t gpa, uint8_t gpb3)
{
    s_remote_a = gpa;
    s_remote_b = (uint8_t)((gpb3 & 0x07u) << 1);
    s_remote_until_ms = link_uptime_ms() + REMOTE_TTL_MS;
    valves_flush();
}

uint8_t valves_eff_a(void)
{
    return s_eff_a;
}

uint8_t valves_eff_b(void)
{
    return s_eff_b;
}

void valves_poll(void)
{
    valves_flush();
    valves_pwm_peak_hold_poll();
}

uint8_t valves_remote_comp_request(void)
{
    if ((int32_t)(link_uptime_ms() - s_remote_until_ms) >= 0) {
        return 0;
    }
    return (uint8_t)((s_remote_b >> 2) & 1u);
}

/* ---- VAG mode API ---- */

void valves_vag_set(vag_valve_t v, uint8_t on)
{
    if (v > VAG_VALVE_DUMP_B) return;
    if (on) {
        s_vag_valves |= (1u << v);
        s_pull_until_ms = link_uptime_ms() + T_PULL_MS;
    } else {
        s_vag_valves &= (uint8_t)~(1u << v);
    }
    valves_flush();
}

void valves_vag_all_off(void)
{
    s_vag_valves = 0;
    valves_flush();
}

/* ---- Peak&Hold PWM on PC5 (TIM3_CH2) ---- */

void valves_pwm_peak_hold_init(void)
{
    RCC_AHB2ENR |= (1u << 2);    /* GPIOC clock */
    RCC_APB1ENR1 |= (1u << 1);   /* TIM3 clock */
    /* PC5 = AF2 (TIM3_CH2) */
    GPIOC_MODER = (GPIOC_MODER & ~(3u << 10)) | (2u << 10); /* AF */
    GPIOC_AFR0 &= ~(0xFu << 20);
    GPIOC_AFR0 |= (2u << 20);    /* AF2 */
    /* TIM3 PWM mode 1 on CH2 */
    PWM_CR1 = 0;
    PWM_PSC = PWM_PSC_VAL;
    PWM_ARR = PWM_ARR_VAL;
    PWM_CCMR1 = (1u << 3) | (6u << 12); /* OC2PE + PWM mode 1 (110) on CH2 */
    PWM_CCR2 = 0;
    PWM_CCER = (1u << 4);    /* CC2E */
    PWM_EGR = 1u;            /* UG */
    PWM_CR1 = (1u << 7) | 1u; /* ARPE + CEN */
    s_rail_on = 0;
    s_pull_until_ms = 0;
}

void valves_pwm_peak_hold_poll(void)
{
    uint32_t now = link_uptime_ms();
    uint8_t any_valve = s_vag_valves;
    /* Also consider classic mode active valves */
    const settings_t *st = settings_get();
    if (!(st->ctrl_flags & SETTINGS_CTRL_VAG_MODE)) {
        any_valve = (s_eff_a != 0) || (s_eff_b & 0x0Fu); /* any GPA or GPB0-3 */
    }

    if (any_valve) {
        if (!s_rail_on) {
            /* New valve turning on: start pull-in at 100% */
            PWM_CCR2 = PWM_PULL_DUTY;
            s_pull_until_ms = now + T_PULL_MS;
            s_rail_on = 1;
        } else if ((int32_t)(now - s_pull_until_ms) >= 0) {
            /* Pull-in window elapsed: drop to hold duty */
            PWM_CCR2 = PWM_HOLD_DUTY;
        }
    } else {
        /* All valves off: rail to 0 */
        if (s_rail_on) {
            PWM_CCR2 = 0;
            s_rail_on = 0;
            s_pull_until_ms = 0;
        }
    }
}