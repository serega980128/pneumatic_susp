#include "valves.h"
#include "compressor.h"
#include "link.h"
#include "mcp23017.h"
#include "settings.h"
#include "adc.h"
#include "journal.h"
#include "service.h"
#include <stddef.h>

extern uint16_t g_adc[13];

/* GPA bits: FL up0 dn1, FR up2 dn3, RL up4 dn5, RR up6 dn7
   GPB bits: 1=EXIT_AIR_EXTERNAL, 2=COMPRESSOR_ON, 3=EXIT_AIR_VAG (0=reserved) */
#define VALVES_ADDR 0x21u
#define REMOTE_TTL_MS 3000u

/* High-side rail enable on PC5 (GPIO, active high -> Q19 -> BTS6143D IN low).
 * PC5 has no hardware timer output on STM32G431 (TIM3_CH2 is PA4/PA7/PB5/PC7;
 * the only timer function on PC5 is TIM1_CH4N, shared with PASM CH4).
 * Peak&hold is generated in software: TIM7 5 kHz ISR -> 500 Hz PWM, 10 steps
 * (100% pull-in for 100 ms, then 30% hold). */
#define RCC_AHB2ENR   (*(volatile uint32_t *)0x4002104Cu)
#define RCC_APB1ENR1  (*(volatile uint32_t *)0x40021058u)
#define GPIOC_BASE    (0x48000800u)
#define GPIOC_MODER   (*(volatile uint32_t *)(GPIOC_BASE + 0x00u))
#define GPIOC_OTYPER  (*(volatile uint32_t *)(GPIOC_BASE + 0x04u))
#define GPIOC_PUPDR   (*(volatile uint32_t *)(GPIOC_BASE + 0x0Cu))
#define GPIOC_BSRR    (*(volatile uint32_t *)(GPIOC_BASE + 0x18u))

#define TIM7_BASE     (0x40001400u)
#define TIM7_CR1      (*(volatile uint32_t *)(TIM7_BASE + 0x00u))
#define TIM7_DIER     (*(volatile uint32_t *)(TIM7_BASE + 0x0Cu))
#define TIM7_SR       (*(volatile uint32_t *)(TIM7_BASE + 0x10u))
#define TIM7_PSC      (*(volatile uint32_t *)(TIM7_BASE + 0x28u))
#define TIM7_ARR      (*(volatile uint32_t *)(TIM7_BASE + 0x2Cu))

/* BTS6143D input turn-on/off = 250..500 us (charge pump). 250 Hz, 20 steps:
 * normal hold 70 % (OFF 1.2 ms) keeps manual valves quiet; while the compressor
 * runs the large receiver valve needs more holding force or it hammers under
 * flow -> boost hold 85 % (OFF 600 us, still > toff max). */
#define PWM_STEPS            (20u)  /* 350 Hz PWM, 20 steps of 143 us (TIM7 @7 kHz) */
#define PWM_PULL_STEPS       (20u)  /* 100 % */
#define PWM_HOLD_STEPS       (8u)   /* 40 %: min reliable with freewheel diodes (35% borderline, 30% drops) */
#define PWM_HOLD_BOOST_STEPS (9u)   /* 45 % during compressor run */
#define PWM_ISR_ARR          (2284u) /* 16 MHz / 2285 = 7.002 kHz */
static uint8_t s_pwm_hold_steps = PWM_HOLD_STEPS;
static uint8_t s_pwm_boost_steps = PWM_HOLD_BOOST_STEPS;
#define T_PULL_MS       (300u) /* 300 ms pull-in window */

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

/* SERVICE output test: direct MCP output overlay (bit = GPA0..7 / GPB0..7). */
static uint8_t s_test_a;
static uint8_t s_test_b;
static uint32_t s_test_until_ms;
/* VAG receiver pressure sampler: open GPB3, wait equalisation, read g_adc[12]. */
static uint8_t s_rx_meas_active;
static uint8_t s_rx_meas_valid;
static uint16_t s_rx_meas_raw;
static uint32_t s_rx_meas_until;
static uint32_t s_rx_meas_next;
#define VALVE_TEST_TTL_MS (2000u)

/* VAG mode state */
static uint8_t s_vag_valves;     /* bitmask of active VAG valves */
static uint8_t s_vag_up;         /* bit c: corner c lift (corner + receiver valve) */
static uint8_t s_vag_dn;         /* bit c: corner c lower (corner + atmosphere) */
static uint32_t s_pull_until_ms; /* peak&hold pull-in timer */
static uint8_t s_rail_on;        /* PC5 rail state */
static volatile uint8_t s_pwm_duty; /* 0..10 high steps per PWM period */
static volatile uint8_t s_pwm_step; /* software PWM phase 0..9 */
static uint16_t s_prev_active_bits; /* for new-valve rising-edge pull-in */

/* ---- F1 runtime current diagnostics on I_VALVES (mux ch10) ---- */
#define ICUR_SAMPLE_MS      (15u)
#define ICUR_AVG_N          (10u)   /* ~150 ms average over 200 Hz PWM phases */
#define ICUR_SETTLE_MS      (300u)  /* ignore pull-in window */
#define ICUR_MIN_TOTAL_MA   (10u)   /* any output active -> at least this much */
#define ICUR_OVC_PER_OUT_MA (900u)  /* classic valves: >0.9 A per active output */
#define ICUR_OVC_PER_OUT_MA_VAG (1800u) /* VAG block solenoids are larger (~1-1.5 A)! */
#define ICUR_STUCK_MA       (40u)   /* outputs off -> current means stuck stage */
#define ICUR_NO_RESP_MS     (500u)
#define ICUR_OVC_MS         (200u)
#define ICUR_STUCK_MS       (300u)

static uint32_t s_icur_acc;
static uint8_t s_icur_n;
static uint16_t s_icur_avg_counts;
static uint16_t s_icur_ma;
static uint32_t s_icur_active_since;
static uint8_t s_icur_was_active;
static uint32_t s_icur_noresp_since;
static uint32_t s_icur_ovc_since;
static uint32_t s_icur_stuck_since;
static uint8_t s_icur_flt_log; /* bit0 noresp, bit1 ovc, bit2 stuck */

/* VAG logical-to-physical mapping (user's wiring 2026-12-17):
 * FL_FILL -> GPA0 (UP_FL)
 * FR_FILL -> GPA2 (UP_FR)
 * RL_FILL -> GPA4 (UP_RL)
 * RR_FILL -> GPA6 (UP_RR)
 * RECV_FILL -> GPB3 (EXIT_AIR_VAG = EAV)
 * COMP_A -> GPB0 (RESERVED, pilot line)
 * DUMP_B -> GPB1 (EXIT_AIR_EXTERNAL = EAE)
 * (mapping is applied directly in valves_flush) */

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
    uint8_t ta = 0, tb = 0;
    uint32_t now_ms = link_uptime_ms();
    if (service_active() && (int32_t)(now_ms - s_test_until_ms) < 0) {
        ta = s_test_a;
        tb = s_test_b;
    } else if (s_test_a != 0u || s_test_b != 0u) {
        s_test_a = 0;
        s_test_b = 0;
    }

    if (vag) {
        /* VAG wiring: corners on GPA0/2/4/6 (UP_*), receiver valve GPB3
         * (EXIT_AIR_VAG), atmosphere GPB1 (EXIT_AIR_EXTERNAL), compressor
         * permit GPB2 (COMPRESSOR_ON), pilot line GPB0 (RESERVED).
         * lift = corner + receiver, lower = corner + atmosphere,
         * charge = compressor + pilot + receiver, unload = pilot + atmosphere. */
        ea = 0;
        eb = 0;
        if (compressor_dump()) {
            /* Unload pilot line: close every valve, open pilot + atmosphere. */
            if (compressor_valve_a()) eb |= 0x01u; /* GPB0 pilot */
            eb |= 0x02u;                           /* GPB1 atmosphere */
        } else {
            uint8_t corners = (uint8_t)(s_vag_up | s_vag_dn |
                              (s_vag_valves & 0x0Fu));
            for (uint8_t c = 0; c < 4u; c++) {
                if ((corners & (1u << c)) != 0u) {
                    ea |= (uint8_t)(1u << (2u * c)); /* GPA0/2/4/6 */
                }
            }
            /* Receiver valve: lift, receiver charge or pressure sample pulse. */
            if (s_vag_up != 0u || (s_vag_valves & (1u << VAG_VALVE_RECV_FILL)) != 0u ||
                compressor_permit() || s_rx_meas_active) {
                eb |= 0x08u; /* GPB3 receiver */
            }
            /* Atmosphere: lowering or manual dump request. */
            if (s_vag_dn != 0u || (s_vag_valves & (1u << VAG_VALVE_DUMP_B)) != 0u ||
                ((s_panel_b >> 3) & 1u)) {
                eb |= 0x02u; /* GPB1 atmosphere */
            }
            if (compressor_valve_a()) eb |= 0x01u; /* GPB0 pilot */
            if (compressor_permit())  eb |= 0x04u; /* GPB2 compressor */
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
    ea |= ta;
    eb |= tb;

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
    if (!mcp23017_flush(&s_valves)) {
        link_error_raise(LINK_ERR_I2C_BUS);
    }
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
    s_vag_up = 0;
    s_vag_dn = 0;
    s_test_a = 0;
    s_test_b = 0;
    s_test_until_ms = 0;
    s_rx_meas_active = 0;
    s_rx_meas_valid = 0;
    s_rx_meas_raw = 0;
    s_rx_meas_until = 0;
    s_rx_meas_next = 0;
    s_pull_until_ms = 0;
    s_rail_on = 0;
    valves_pwm_peak_hold_init();
    uint8_t ok = mcp23017_init(&s_valves, VALVES_ADDR, 0x00u, 0x00u); /* all outputs, OLAT=0 */
    if (!ok) {
        link_error_raise(LINK_ERR_I2C_BUS);
    }
    return ok;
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
        /* VAG: up = corner + receiver valve, down = corner + atmosphere. */
        uint8_t bit = (uint8_t)(1u << corner);
        if (up) {
            s_vag_up |= bit;
            s_vag_dn &= (uint8_t)~bit;
        } else if (dn) {
            s_vag_dn |= bit;
            s_vag_up &= (uint8_t)~bit;
        } else {
            s_vag_up &= (uint8_t)~bit;
            s_vag_dn &= (uint8_t)~bit;
        }
        if (up || dn) {
            s_pull_until_ms = link_uptime_ms() + T_PULL_MS;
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
        /* VAG manual buttons: up opens corner(s) + receiver valve,
         * down opens corner(s) + atmosphere valve. */
        uint8_t up_m = 0, dn_m = 0;
        if (b->up_fl) up_m |= 0x01u;
        if (b->dn_fl) dn_m |= 0x01u;
        if (b->up_fr) up_m |= 0x02u;
        if (b->dn_fr) dn_m |= 0x02u;
        if (b->up_rl) up_m |= 0x04u;
        if (b->dn_rl) dn_m |= 0x04u;
        if (b->up_rr) up_m |= 0x08u;
        if (b->dn_rr) dn_m |= 0x08u;
        if (b->up_fax) up_m |= 0x03u;
        if (b->dn_fax) dn_m |= 0x03u;
        if (b->up_rax) up_m |= 0x0Cu;
        if (b->dn_rax) dn_m |= 0x0Cu;
        if (b->up_all) up_m |= 0x0Fu;
        if (b->dn_all) dn_m |= 0x0Fu;
        /* corner up wins over down (same interlock as classic) */
        up_m &= (uint8_t)~dn_m;
        uint8_t changed = (uint8_t)((s_vag_up ^ up_m) | (s_vag_dn ^ dn_m));
        s_vag_up = up_m;
        s_vag_dn = dn_m;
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
    s_vag_up = 0;
    s_vag_dn = 0;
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

static uint8_t icur_popcount(uint8_t v)
{
    uint8_t n = 0;
    while (v != 0u) {
        n = (uint8_t)(n + (v & 1u));
        v >>= 1;
    }
    return n;
}

static void icur_check(uint32_t now)
{
    uint8_t cnt = (uint8_t)(icur_popcount(s_eff_a) + icur_popcount((uint8_t)(s_eff_b & 0x0Fu)));
    if (cnt != 0u) {
        if (!s_icur_was_active) {
            s_icur_was_active = 1;
            s_icur_active_since = now;
            s_icur_noresp_since = 0;
            s_icur_ovc_since = 0;
        }
        s_icur_stuck_since = 0;
    } else {
        s_icur_was_active = 0;
        s_icur_noresp_since = 0;
        s_icur_ovc_since = 0;
        if (s_icur_stuck_since == 0) s_icur_stuck_since = now;
    }
    if ((settings_get()->ctrl_flags & SETTINGS_CTRL_SIM_PLANT) != 0u) {
        return; /* SIM: currents belong to physical rails, verdicts skipped */
    }
    if (cnt != 0u && (uint32_t)(now - s_icur_active_since) < ICUR_SETTLE_MS) return;

    if (cnt != 0u) {
        s_icur_stuck_since = 0;
        if (s_icur_ma < ICUR_MIN_TOTAL_MA) {
            if (s_icur_noresp_since == 0) s_icur_noresp_since = now;
            if (now - s_icur_noresp_since >= ICUR_NO_RESP_MS) {
                link_error_raise(LINK_ERR_VALVE_RESPONSE);
                if (!(s_icur_flt_log & 1u)) {
                    s_icur_flt_log |= 1u;
                    journal_log(JEV_VALVE_FAULT, 0xFFu, 1u, cnt, s_icur_ma, s_eff_a);
                }
            }
        } else {
            s_icur_noresp_since = 0;
            s_icur_flt_log &= (uint8_t)~1u;
        }
        uint32_t ovc_per_out = ((settings_get()->ctrl_flags & SETTINGS_CTRL_VAG_MODE) != 0u)
                                   ? ICUR_OVC_PER_OUT_MA_VAG
                                   : ICUR_OVC_PER_OUT_MA;
        uint32_t ovc_lim = ovc_per_out * (uint32_t)cnt;
        if ((uint32_t)s_icur_ma > ovc_lim) {
            if (s_icur_ovc_since == 0) s_icur_ovc_since = now;
            if (now - s_icur_ovc_since >= ICUR_OVC_MS) {
                link_error_raise(LINK_ERR_VALVE_RESPONSE);
                if (!(s_icur_flt_log & 2u)) {
                    s_icur_flt_log |= 2u;
                    journal_log(JEV_VALVE_FAULT, 0xFFu, 2u, cnt, s_icur_ma, s_eff_a);
                }
            }
        } else {
            s_icur_ovc_since = 0;
            s_icur_flt_log &= (uint8_t)~2u;
        }
    } else {
        s_icur_noresp_since = 0;
        s_icur_ovc_since = 0;
        if (s_icur_ma > ICUR_STUCK_MA) {
            if (now - s_icur_stuck_since >= ICUR_STUCK_MS) {
                link_error_raise(LINK_ERR_POWER_STAGE_STUCK);
                if (!(s_icur_flt_log & 4u)) {
                    s_icur_flt_log |= 4u;
                    journal_log(JEV_VALVE_FAULT, 0xFFu, 3u, 0u, s_icur_ma, 0u);
                }
            }
        } else {
            s_icur_stuck_since = now;
            s_icur_flt_log &= (uint8_t)~4u;
        }
    }
}

/* Called from the main ADC scan for mux ch10 (I_VALVES): raw samples arrive
 * every ~14 ms, walking PWM phases (14 mod 5 ms); 10 samples = 2 full cycles. */
void valves_current_sample(uint16_t raw_counts)
{
    s_icur_acc += raw_counts;
    if (++s_icur_n >= ICUR_AVG_N) {
        s_icur_avg_counts = (uint16_t)(s_icur_acc / ICUR_AVG_N);
        s_icur_acc = 0;
        s_icur_n = 0;
        s_icur_ma = adc_is_ma_from_counts(s_icur_avg_counts);
        icur_check(link_uptime_ms());
    }
}

uint16_t valves_avg_current_ma(void)
{
    return s_icur_ma;
}

static void vag_rx_measure_poll(void)
{
    const settings_t *st = settings_get();
    if ((st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) == 0u) {
        if (s_rx_meas_active) {
            s_rx_meas_active = 0;
            valves_flush();
        }
        s_rx_meas_valid = 0;
        s_rx_meas_next = 0;
        return;
    }
    uint32_t now = link_uptime_ms();
    if (s_rx_meas_active) {
        if ((int32_t)(now - s_rx_meas_until) >= 0) {
            s_rx_meas_raw = g_adc[12]; /* sensor sees receiver through GPB3 */
            s_rx_meas_valid = 1;
            s_rx_meas_active = 0;
            s_rx_meas_next = now + 2000u;
            valves_flush();
        }
        return;
    }
    if (!compressor_request_eff()) {
        /* No air request: do not click GPB3 in idle (bench/manual). */
        s_rx_meas_valid = 0;
        s_rx_meas_next = 0;
        return;
    }
    if (s_vag_up != 0u || s_vag_dn != 0u || s_vag_valves != 0u ||
        compressor_permit() || compressor_valve_a() || compressor_dump()) {
        return; /* receiver already open via lift/charge, or valves busy */
    }
    if (!s_rx_meas_valid && s_rx_meas_next == 0u) {
        s_rx_meas_active = 1;
        s_rx_meas_until = now + 400u; /* equalisation + ADC filter settle */
        valves_flush();
    }
}

void valves_poll(void)
{
    valves_flush();
    vag_rx_measure_poll();
    valves_pwm_peak_hold_poll();
}

uint8_t valves_vag_rx_valid(void)
{
    return s_rx_meas_valid;
}

uint16_t valves_vag_rx_raw(void)
{
    return s_rx_meas_raw;
}

uint8_t valves_vag_rx_sampling(void)
{
    return s_rx_meas_active;
}

uint8_t valves_remote_comp_request(void)
{
    if ((int32_t)(link_uptime_ms() - s_remote_until_ms) >= 0) {
        return 0;
    }
    return (uint8_t)((s_remote_b >> 2) & 1u);
}

void valves_test_set(uint8_t gpa, uint8_t gpb)
{
    if (!service_active()) {
        s_test_a = 0;
        s_test_b = 0;
        return;
    }
    s_test_a = gpa;
    s_test_b = gpb;
    s_test_until_ms = link_uptime_ms() + VALVE_TEST_TTL_MS;
    valves_flush();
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
    s_vag_up = 0;
    s_vag_dn = 0;
    valves_flush();
}

/* ---- Software peak&hold PWM on PC5 (TIM7 ISR) ----
 * PC5 has no hardware timer output on STM32G431 (TIM3_CH2 is PA4/PA7/PB5/PC7).
 * TIM7 (IRQ55) ticks at 5 kHz; 10 steps form a 500 Hz PWM. PC5 high turns Q19
 * on, pulling BTS6143D IN low -> 12V_valve rail ON. */
void TIM7_IRQHandler(void)
{
    if ((TIM7_SR & 1u) != 0u) {
        TIM7_SR &= ~1u;
        uint8_t duty = s_pwm_duty;
        if (duty == 0u) {
            return; /* rail is controlled directly by power_valves_set() */
        }
        uint8_t st = s_pwm_step;
        if (st >= PWM_STEPS) st = 0;
        s_pwm_step = (uint8_t)((st + 1u) % PWM_STEPS);
        if (st < duty) {
            GPIOC_BSRR = (1u << 5u);
        } else {
            GPIOC_BSRR = (1u << (5u + 16u));
        }
    }
}

static void valves_current_retrigger(void)
{
    /* New valve / re-pull-in: ignore the 100% peak inrush in the monitor. */
    s_icur_active_since = link_uptime_ms();
    s_icur_noresp_since = 0;
    s_icur_ovc_since = 0;
}

void valves_pwm_config(uint16_t freq_hz, uint8_t hold_steps)
{
    if (hold_steps == 0u) {
        /* reset to defaults: 350 Hz, hold 40/45 % */
        freq_hz = 350u;
        s_pwm_hold_steps = PWM_HOLD_STEPS;
        s_pwm_boost_steps = PWM_HOLD_BOOST_STEPS;
    } else {
        if (hold_steps > PWM_STEPS) hold_steps = PWM_STEPS;
        s_pwm_hold_steps = hold_steps;
        s_pwm_boost_steps = hold_steps;
    }
    if (freq_hz < 50u) freq_hz = 50u;
    if (freq_hz > 1000u) freq_hz = 1000u;
    uint32_t arr = 16000000u / ((uint32_t)freq_hz * PWM_STEPS);
    if (arr < 16u) arr = 16u;
    TIM7_ARR = (uint16_t)(arr - 1u);
}

void valves_pwm_peak_hold_init(void)
{
    RCC_AHB2ENR |= (1u << 2);    /* GPIOC clock */
    GPIOC_MODER = (GPIOC_MODER & ~(3u << 10)) | (1u << 10); /* PC5 output */
    GPIOC_OTYPER &= ~(1u << 5);  /* push-pull */
    GPIOC_PUPDR &= ~(3u << 10);
    GPIOC_BSRR = (1u << (5u + 16u)); /* start low (rail off) */
    s_pwm_duty = 0;
    s_pwm_step = 0;
    s_prev_active_bits = 0;

    RCC_APB1ENR1 |= (1u << 5);   /* TIM7 clock */
    TIM7_CR1 = 0;
    TIM7_PSC = 0;
    TIM7_ARR = PWM_ISR_ARR;
    TIM7_DIER = (1u << 0);       /* UIE */
    TIM7_SR = 0;
    *(volatile uint8_t *)0xE000E437u = 0x60u; /* IRQ55 priority 6 */
    *(volatile uint32_t *)0xE000E104u |= (1u << 23); /* NVIC ISER1: IRQ55 */
    TIM7_CR1 = 1u;               /* CEN */

    s_rail_on = 0;
    s_pull_until_ms = 0;
}

void valves_pwm_peak_hold_poll(void)
{
    uint32_t now = link_uptime_ms();
    /* Physical effective outputs for both modes (includes supervisor and test overlay). */
    uint16_t active_bits = (uint16_t)s_eff_a | ((uint16_t)(s_eff_b & 0x0Fu) << 8u);
    uint16_t rising = (uint16_t)(active_bits & (uint16_t)~s_prev_active_bits);

    if (active_bits != 0u) {
        if (!s_rail_on) {
            /* rail was off: full pull-in for the first valve */
            s_pwm_step = 0;
            s_pwm_duty = PWM_PULL_STEPS; /* 100% pull-in */
            s_pull_until_ms = now + T_PULL_MS;
            s_rail_on = 1;
            valves_current_retrigger();
        } else if (rising != 0u) {
            /* another valve just turned on while rail is in hold: re-trigger 100% */
            s_pwm_step = 0;
            s_pwm_duty = PWM_PULL_STEPS;
            s_pull_until_ms = now + T_PULL_MS;
            valves_current_retrigger();
        } else if ((int32_t)(now - s_pull_until_ms) >= 0) {
            if (compressor_permit() || compressor_valve_a()) {
                s_pwm_duty = s_pwm_boost_steps; /* 85%: receiver valve under flow */
            } else {
                s_pwm_duty = s_pwm_hold_steps; /* 70% normal hold */
            }
        }
    } else {
        if (s_rail_on) {
            s_pwm_duty = 0;
            GPIOC_BSRR = (1u << (5u + 16u)); /* rail off */
            s_rail_on = 0;
            s_pull_until_ms = 0;
        }
    }
    s_prev_active_bits = active_bits;
}