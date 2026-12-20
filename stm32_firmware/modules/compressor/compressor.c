#include "compressor.h"
#include "adc.h"
#include "led.h"
#include "link.h"
#include "settings.h"
#include "buzzer.h"
#include "valves.h"
#include "journal.h"
#include <stddef.h>

/* Compressor supervisor (phase F1, PLAN_2026-12-13 block 2).
 * The hardware pressure switch on the receiver does the cut-in/cut-out
 * switching in series with the compressor power relay; this module only
 * grants/revokes permission (GPB2 small relay) and drives compressor
 * valve A (GPB1) + unload dump (GPB3) through valves_flush().
 * GPB1/GPB2/GPB3 physical ownership: see valves.c (supervisor overrides). */

#define COMP_TEMP_STOP_X10        (850)   /* 85.0 C (sensor on case; core hotter) */
#define COMP_TEMP_RESTART_X10     (600)   /* 60.0 C */
/* Bench override 2026-12-20 per owner request: 8 V instead of 12 V (12 V is the
 * vehicle default; restore 12000/11800 before installation in the car). */
#define COMP_VCAR_PERMIT_MV       (8000u)
#define COMP_VCAR_REVOKE_MV       (7800u)
/* Receiver pressure thresholds in bar x10; converted to ADC counts through the
 * receiver sensor calibration (VAG valve-block sensor 0.25..4.75 V = 0..16 bar:
 * 199 counts at 0 bar, 22372 counts/bar*100). Mechanical pressostat cuts out at
 * 200 psi (13.8 bar) / cuts in at 170 psi (11.7 bar). */
#define COMP_PRESS_REQ_BAR_X10      (110u) /* below 11.0 bar: air is wanted */
#define COMP_PRESS_LOW_BAR_X10      (100u) /* below 10.0 bar: dry-run window check */
#define COMP_PRESS_FULL_BAR_X10     (130u) /* 13.0 bar: stop before pressostat */
#define COMP_PRESS_RISE_MIN_BAR_X10 (1u)   /* 0.1 bar rise in 20 s dry-run window */
#define COMP_DRYRUN_WINDOW_MS     (20000u)
#define COMP_DRYRUN_MAX_ATTEMPTS  (3u)
#define COMP_COOLDOWN_MS          (60000u)
#define COMP_RUN_MAX_MS           (180000u)
#define COMP_UNLOAD_MS            (1000u)
#define COMP_SAMPLE_MS            (200u)
/* NTC is on the head case: ~15-20 s thermal lag plus +4..5 C heat soak after
 * stop (measured 2026-12-20: 76 C at stop -> 80 C peak). Predict the surface
 * temperature ahead by the slope before comparing with the 85 C stop limit. */
#define COMP_TEMP_LAG_S           (15)
#define COMP_REACT_RUN_MS         (60000u) /* accumulated run for sensor reaction test */
#define COMP_TEMP_MIN_COUNTS      (40u)    /* below: sensor shorted */
#define COMP_TEMP_MAX_COUNTS      (4050u)  /* above ~-37C equiv: sensor open */
#define COMP_HOURS_SAVE_SEC       (60u)

#define RCC_APB1ENR1_REG (*(volatile uint32_t *)0x40021058u)
#define RCC_AHB2ENR_REG  (*(volatile uint32_t *)0x4002104Cu)
#define GPIOA_MODER_REG  (*(volatile uint32_t *)0x48000000u)
#define GPIOA_PUPDR_REG  (*(volatile uint32_t *)(0x48000000u + 0x0Cu))
#define GPIOA_IDR_REG    (*(volatile uint32_t *)(0x48000000u + 0x10u))
#define RTC_CR_REG       (*(volatile uint32_t *)0x40002800u)
#define RTC_BKP0R_REG    (*(volatile uint32_t *)(0x40002800u + 0x100u))

/* NTC counts at -40..150 C step 5 (Rpu 3.3k to +3.3V_MCU, NTC 10k B3950,
 * series 1k + clamp + filter per netlist: V = 3.3*Rn/(3300+Rn)). */
static const uint16_t s_ntc_tab[39] = {
    4062, 4048, 4029, 4003, 3971, 3929, 3875, 3809, 3729, 3633,
    3519, 3389, 3242, 3079, 2903, 2717, 2524, 2328, 2133, 1943,
    1760, 1586, 1424, 1275, 1138, 1014, 903, 803, 715, 636,
    566, 504, 450, 402, 359, 322, 289, 259, 234
};

static uint8_t s_state;
static uint8_t s_dest;
static uint8_t s_req;
static uint8_t s_inhibit; /* lift-droop: never start, stop RUN */
static uint8_t s_permit;
static uint8_t s_valve_a;
static uint8_t s_dump;
static uint8_t s_temp_inhibit;
static uint8_t s_attempts;
static uint8_t s_fault_dry;
static uint8_t s_fault_temp;
static int16_t s_temp_x10;
static int16_t s_temp_filt_x10;
static int16_t s_slope_x10_s;
static int16_t s_temp_ring[6];
static uint8_t s_temp_ring_pos;
static uint8_t s_temp_filt_valid;
static int16_t s_temp_stop_x10 = COMP_TEMP_STOP_X10;
static int16_t s_temp_restart_x10 = COMP_TEMP_RESTART_X10;
static uint8_t s_temp_valid;
static uint32_t s_state_since_ms;
static uint32_t s_run_start_ms;
static uint32_t s_press_start;
static uint8_t s_dry_checked;
static uint8_t s_full_cnt;
static uint32_t s_run_accum_ms;
static int16_t s_react_base_x10;
static uint8_t s_react_done;
static uint32_t s_last_sample_ms;
static uint32_t s_last_poll_ms;
static uint16_t s_recv_cnt;
static uint16_t s_last_tc;
static uint32_t s_vcar_mv;
static uint32_t s_hours_base;
static uint32_t s_hours_saved;
static uint8_t s_service_prev;

static uint32_t rx_press_scale_x100(void)
{
    const settings_t *st = settings_get();
    uint32_t ps = st->press_scale_rx;
    if (ps < 1000u) {
        ps = 22372u; /* VAG sensor defaults if calibration not stored yet */
    }
    return ps;
}

static uint16_t rx_counts_from_bar_x10(uint32_t bar_x10)
{
    const settings_t *st = settings_get();
    uint32_t pz = st->press_zero_rx;
    if (st->press_scale_rx < 1000u) {
        pz = 199u; /* VAG sensor 0.25 V -> 0 bar through 5.6k/10k divider */
    }
    return (uint16_t)(pz + (rx_press_scale_x100() * bar_x10 + 500u) / 1000u);
}

static int16_t temp_x10_from_counts(uint16_t counts)
{
    if (counts >= s_ntc_tab[0]) {
        return -400;
    }
    if (counts <= s_ntc_tab[38]) {
        return 1500;
    }
    for (int i = 0; i < 38; i++) {
        uint16_t hi = s_ntc_tab[i];
        uint16_t lo = s_ntc_tab[i + 1];
        if (counts <= hi && counts >= lo) {
            uint32_t den = (uint32_t)(hi - lo);
            uint32_t num = (uint32_t)(hi - counts);
            return (int16_t)(-400 + 50 * i + (int32_t)((50u * num + den / 2u) / den));
        }
    }
    return 1500;
}

static void bkp_write_hours(uint32_t sec)
{
    RTC_BKP0R_REG = sec;
    s_hours_saved = sec;
}

static int16_t temp_predicted_x10(void)
{
    int32_t p = s_temp_filt_x10;
    int32_t sl = s_slope_x10_s;
    if (sl > 0) {
        if (sl > 100) sl = 100; /* clamp 10 C/s to reject noise spikes */
        p += sl * COMP_TEMP_LAG_S;
    }
    if (p > 2000) p = 2000;
    if (p < -400) p = -400;
    return (int16_t)p;
}

static void enter_unload(uint8_t dest, uint32_t now_ms)
{
    uint8_t prev = s_state;
    if (prev == COMP_STATE_RUN && s_temp_valid && s_temp_filt_x10 > s_temp_restart_x10) {
        s_temp_inhibit = 1; /* hot stop: no restart until cooled to trestart */
    }
    s_state = COMP_STATE_UNLOAD;
    s_dest = dest;
    s_state_since_ms = now_ms;
    s_permit = 0;
    s_dump = 1; /* valve A stays on during unload, closed when it ends */
    journal_log(JEV_COMP_UNLOAD, 0xFFu, prev, dest, s_recv_cnt, (uint16_t)s_temp_x10);
    if (prev == COMP_STATE_RUN && dest != COMP_STATE_FAULT) {
        journal_log(JEV_COMP_STOP, 0xFFu, dest, s_recv_cnt, (uint16_t)s_temp_x10, s_attempts);
    }
}

static void enter_run(uint32_t now_ms)
{
    s_state = COMP_STATE_RUN;
    s_state_since_ms = now_ms;
    s_run_start_ms = now_ms;
    s_press_start = s_recv_cnt;
    s_dry_checked = 0;
    s_full_cnt = 0;
    s_permit = 1;
    s_valve_a = 1;
    if (s_run_accum_ms == 0u && s_temp_valid && !s_react_done) {
        s_react_base_x10 = s_temp_x10;
    }
    journal_log(JEV_COMP_START, 0xFFu, s_recv_cnt, (uint16_t)s_temp_x10, s_attempts, 0u);
}

void compressor_fault_clear(void)
{
    uint8_t had_fault = (uint8_t)(s_fault_dry || s_fault_temp);
    s_fault_dry = 0;
    s_fault_temp = 0;
    s_attempts = 0;
    s_run_accum_ms = 0;
    s_react_done = 0;
    if (s_state == COMP_STATE_FAULT) {
        s_state = COMP_STATE_OFF;
        s_state_since_ms = link_uptime_ms();
    }
    if (had_fault) {
        journal_log(JEV_COMP_FAULT_CLR, 0xFFu, 0u, 0u, 0u, 0u);
    }
}

void compressor_init(void)
{
    RCC_AHB2ENR_REG |= (1u << 0);          /* GPIOA clock (PA3 service toggle) */
    GPIOA_MODER_REG &= ~(3u << 6);         /* PA3 input */
    GPIOA_PUPDR_REG = (GPIOA_PUPDR_REG & ~(3u << 6)) | (1u << 6); /* pull-up */
    s_service_prev = ((GPIOA_IDR_REG >> 3) & 1u) ? 0u : 1u;

    RCC_APB1ENR1_REG |= (1u << 27);        /* RTCAPB clock for BKP access */
    RTC_CR_REG |= (1u << 7);               /* DBP: backup domain write enable */
    s_hours_base = RTC_BKP0R_REG;
    if (s_hours_base > 100000000u) {
        s_hours_base = 0;
    }
    s_hours_saved = s_hours_base;
    {
        const settings_t *st = settings_get();
        if (st->reserved[0] != 0u) {
            s_temp_stop_x10 = (int16_t)st->reserved[0];
            s_temp_restart_x10 = (int16_t)st->reserved[1];
        }
    }

    s_state = COMP_STATE_OFF;
    s_req = 0;
    s_inhibit = 0;
    s_permit = 0;
    s_valve_a = 0;
    s_dump = 0;
    s_temp_inhibit = 0;
    s_attempts = 0;
    s_fault_dry = 0;
    s_fault_temp = 0;
    s_temp_x10 = INT16_MIN;
    s_temp_filt_x10 = 0;
    s_slope_x10_s = 0;
    s_temp_ring_pos = 0;
    s_temp_filt_valid = 0;
    for (int i = 0; i < 6; i++) {
        s_temp_ring[i] = 0;
    }
    s_temp_valid = 0;
    s_state_since_ms = link_uptime_ms();
    s_last_sample_ms = s_state_since_ms;
    s_last_poll_ms = s_state_since_ms;
    s_recv_cnt = 0;
    s_vcar_mv = 0;
    s_run_accum_ms = 0;
    s_react_base_x10 = 0;
    s_react_done = 0;
}

uint8_t compressor_request_eff(void)
{
    return (uint8_t)(s_req || valves_remote_comp_request());
}

void compressor_request_set(uint8_t on)
{
    s_req = on ? 1u : 0u;
}

void compressor_set_inhibit(uint8_t on)
{
    s_inhibit = on ? 1u : 0u;
}

/* Sensor values come from the adc scan EMA (g_adc/g_vcar_mv, adc.c):
 * isolated adc_mux_read() calls from here race the scan burst and return
 * stale previous-channel results (dummy-EOC race in adc_mux_read). */
extern uint16_t g_adc[13];
extern uint16_t g_vcar_mv;

static void sample_sensors(void)
{
    uint16_t tc = g_adc[11]; /* T_COMPRESSOR */
    s_last_tc = tc;
    if ((settings_get()->ctrl_flags & SETTINGS_CTRL_VAG_MODE) != 0u) {
        /* VAG: sensor sits in the gallery; receiver pressure is valid only
         * while the compressor (permit -> GPB3 open) is running, otherwise
         * use the last sample taken by opening GPB3 (valves_vag_rx_*). */
        if (s_state == COMP_STATE_RUN || (valves_eff_b() & 0x08u) != 0u) {
            s_recv_cnt = g_adc[12]; /* receiver valve open: sensor sees receiver */
        } else if (valves_vag_rx_valid()) {
            s_recv_cnt = valves_vag_rx_raw();
        } else {
            s_recv_cnt = 0xFFFFu; /* no valid receiver sample yet: block start */
        }
    } else {
        s_recv_cnt = g_adc[12];  /* P_RECEIVER */
    }
    s_vcar_mv = g_vcar_mv;

    if (tc <= COMP_TEMP_MIN_COUNTS || tc >= COMP_TEMP_MAX_COUNTS) {
        if (!s_fault_temp) {
            journal_log(JEV_COMP_FAULT, 0xFFu, 3u, tc, 0u, 0u);
        }
        s_temp_valid = 0;
        s_temp_filt_valid = 0;
        s_fault_temp = 1; /* open/short is unambiguous: fault immediately */
    } else {
        s_temp_valid = 1;
        s_temp_x10 = temp_x10_from_counts(tc);
        if (!s_temp_filt_valid) {
            s_temp_filt_x10 = s_temp_x10;
            s_slope_x10_s = 0;
            for (int i = 0; i < 6; i++) {
                s_temp_ring[i] = s_temp_x10;
            }
            s_temp_ring_pos = 0;
            s_temp_filt_valid = 1;
        } else {
            int32_t f = ((int32_t)s_temp_filt_x10 * 3 + (int32_t)s_temp_x10) / 4;
            if (f > 2000) f = 2000;
            if (f < -400) f = -400;
            s_temp_filt_x10 = (int16_t)f;
            s_temp_ring_pos = (uint8_t)((s_temp_ring_pos + 1u) % 6u);
            s_temp_ring[s_temp_ring_pos] = s_temp_filt_x10;
            /* 6 entries at 200 ms -> oldest is 1.0 s back */
            int16_t old = s_temp_ring[(s_temp_ring_pos + 1u) % 6u];
            int32_t sl = (int32_t)s_temp_filt_x10 - (int32_t)old;
            s_slope_x10_s = (int16_t)(((int32_t)s_slope_x10_s * 3 + sl) / 4);
        }
        if (s_temp_x10 >= s_temp_stop_x10 || s_temp_filt_x10 >= s_temp_stop_x10) {
            s_temp_inhibit = 1;
        } else if (s_temp_filt_x10 <= s_temp_restart_x10) {
            s_temp_inhibit = 0;
        }
    }
}

void compressor_poll(void)
{
    uint32_t now = link_uptime_ms();
    uint32_t dt = now - s_last_poll_ms;
    s_last_poll_ms = now;

    /* SERVICE toggle rising edge: clear compressor latches (bench proof). */
    uint8_t service_now = ((GPIOA_IDR_REG >> 3) & 1u) ? 0u : 1u;
    if (service_now && !s_service_prev) {
        compressor_fault_clear();
    }
    s_service_prev = service_now;
    led_service_set(service_now);

    if ((uint32_t)(now - s_last_sample_ms) >= COMP_SAMPLE_MS) {
        s_last_sample_ms = now;
        sample_sensors();
    }

    uint8_t req_eff = (uint8_t)(s_req || valves_remote_comp_request());
    uint8_t sys_inhibit = (link_error_mask() & LINK_ERR_CAT2_SYS_MASK) != 0u;

    switch (s_state) {
    case COMP_STATE_OFF:
        if (req_eff && !s_inhibit && !sys_inhibit && !s_fault_dry && !s_fault_temp && s_temp_valid &&
            s_temp_filt_valid && !s_temp_inhibit && s_temp_filt_x10 <= s_temp_restart_x10 &&
            s_vcar_mv >= COMP_VCAR_PERMIT_MV &&
            s_recv_cnt < rx_counts_from_bar_x10(COMP_PRESS_REQ_BAR_X10)) {
            enter_run(now);
        }
        break;

    case COMP_STATE_RUN:
        if (s_recv_cnt < rx_counts_from_bar_x10(COMP_PRESS_FULL_BAR_X10)) {
            s_run_accum_ms += dt;
            s_full_cnt = 0;
        } else if (++s_full_cnt >= 2u) {
            s_attempts = 0; /* tank filled: pressure switch opened */
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (s_temp_valid && s_temp_filt_valid &&
            (s_temp_x10 >= s_temp_stop_x10 ||
             s_temp_filt_x10 >= s_temp_stop_x10 ||
             temp_predicted_x10() >= s_temp_stop_x10)) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (s_vcar_mv < COMP_VCAR_REVOKE_MV) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (!req_eff || s_inhibit || sys_inhibit) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (!s_dry_checked && (uint32_t)(now - s_run_start_ms) >= COMP_DRYRUN_WINDOW_MS) {
            s_dry_checked = 1;
            uint32_t rise = (s_recv_cnt >= s_press_start) ? (s_recv_cnt - s_press_start) : 0u;
            uint32_t rise_min = (rx_press_scale_x100() * COMP_PRESS_RISE_MIN_BAR_X10 + 500u) / 1000u;
            if (s_recv_cnt < rx_counts_from_bar_x10(COMP_PRESS_LOW_BAR_X10) && rise < rise_min) {
                s_attempts++;
                if (s_attempts >= COMP_DRYRUN_MAX_ATTEMPTS) {
                    s_fault_dry = 1;
                    journal_log(JEV_COMP_FAULT, 0xFFu, 1u, s_attempts, s_recv_cnt, (uint16_t)s_temp_x10);
                    enter_unload(COMP_STATE_FAULT, now);
                } else {
                    enter_unload(COMP_STATE_COOLDOWN, now);
                }
                break;
            }
        }
        if ((uint32_t)(now - s_run_start_ms) >= COMP_RUN_MAX_MS &&
            s_recv_cnt < rx_counts_from_bar_x10(COMP_PRESS_FULL_BAR_X10)) {
            enter_unload(COMP_STATE_COOLDOWN, now);
            break;
        }
        if (!s_react_done && s_run_accum_ms >= COMP_REACT_RUN_MS) {
            s_react_done = 1;
            if (s_temp_valid && s_react_base_x10 != 0) {
                int32_t d = (int32_t)s_temp_x10 - (int32_t)s_react_base_x10;
                if (d < 0) {
                    d = -d;
                }
                if (d < 5) { /* floating/unplugged sensor: temp never reacts */
                    s_fault_temp = 1;
                    journal_log(JEV_COMP_FAULT, 0xFFu, 2u, (uint16_t)d, (uint16_t)s_temp_x10, 0u);
                    enter_unload(COMP_STATE_FAULT, now);
                    break;
                }
            }
        }
        break;

    case COMP_STATE_UNLOAD:
        if ((uint32_t)(now - s_state_since_ms) >= COMP_UNLOAD_MS) {
            s_dump = 0;
            s_valve_a = 0;
            s_state = s_dest;
            s_state_since_ms = now;
        }
        break;

    case COMP_STATE_COOLDOWN:
        if ((uint32_t)(now - s_state_since_ms) >= COMP_COOLDOWN_MS) {
            s_state = COMP_STATE_OFF;
            s_state_since_ms = now;
        }
        break;

    case COMP_STATE_FAULT:
    default:
        s_permit = 0;
        s_valve_a = 0;
        s_dump = 0;
        break;
    }

    led_compr_heat_set(s_temp_inhibit);
    if (s_fault_temp) {
        link_error_raise(LINK_ERR_COMP_TEMP);
    }
    if (s_fault_dry) {
        link_error_raise(LINK_ERR_COMP_DRYRUN);
    }

    uint32_t total_sec = s_hours_base + s_run_accum_ms / 1000u;
    if (total_sec - s_hours_saved >= COMP_HOURS_SAVE_SEC) {
        bkp_write_hours(total_sec);
    }
}

uint8_t compressor_permit(void)
{
    return s_permit;
}

uint8_t compressor_valve_a(void)
{
    return s_valve_a;
}

uint8_t compressor_dump(void)
{
    return s_dump;
}

uint8_t compressor_state(void)
{
    return s_state;
}

int16_t compressor_temp_x10(void)
{
    /* When the sensor is invalid, expose raw counts for bench diagnosis
     * (web treats out-of-range values as raw counts, see pnTemp). */
    return s_temp_valid ? s_temp_x10 : (int16_t)s_last_tc;
}

uint8_t compressor_attempts(void)
{
    return s_attempts;
}

uint32_t compressor_run_seconds(void)
{
    return s_hours_base + s_run_accum_ms / 1000u;
}

void compressor_set_thresholds(int16_t stop_x10, int16_t restart_x10)
{
    s_temp_stop_x10 = stop_x10;
    s_temp_restart_x10 = restart_x10;
}

int16_t compressor_temp_stop_x10(void)
{
    return s_temp_stop_x10;
}

int16_t compressor_temp_restart_x10(void)
{
    return s_temp_restart_x10;
}
