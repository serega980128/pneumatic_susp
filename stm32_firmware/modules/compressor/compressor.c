#include "compressor.h"
#include "adc.h"
#include "led.h"
#include "link.h"
#include "settings.h"
#include "buzzer.h"
#include "valves.h"
#include <stddef.h>

/* Compressor supervisor (phase F1, PLAN_2026-12-13 block 2).
 * The hardware pressure switch on the receiver does the cut-in/cut-out
 * switching in series with the compressor power relay; this module only
 * grants/revokes permission (GPB2 small relay) and drives compressor
 * valve A (GPB1) + unload dump (GPB3) through valves_flush().
 * GPB1/GPB2/GPB3 physical ownership: see valves.c (supervisor overrides). */

#define COMP_TEMP_STOP_X10        (1000)  /* 100.0 C */
#define COMP_TEMP_RESTART_X10     (800)   /* 80.0 C */
#define COMP_VCAR_PERMIT_MV       (12000u)
#define COMP_VCAR_REVOKE_MV       (11800u)
/* Receiver pressure thresholds in ADC counts, assuming the sensor span
 * 0-5 V = 0-16 bar (unclamped below the 3.3 V mux rail, so counts are
 * meaningful up to ~10.5 bar; above that they saturate = "full").
 * Recalibrate with the real sensor span in F2. */
#define COMP_PRESS_REQ_COUNTS     (3720u) /* ~12 bar: below this air is wanted */
#define COMP_PRESS_LOW_COUNTS     (3400u) /* ~11 bar? no: below cut-in region */
#define COMP_PRESS_FULL_COUNTS    (4030u) /* saturated/high: pressostat open */
#define COMP_PRESS_RISE_MIN       (90u)   /* counts in the dry-run window */
#define COMP_DRYRUN_WINDOW_MS     (20000u)
#define COMP_DRYRUN_MAX_ATTEMPTS  (3u)
#define COMP_COOLDOWN_MS          (60000u)
#define COMP_RUN_MAX_MS           (180000u)
#define COMP_UNLOAD_MS            (1000u)
#define COMP_SAMPLE_MS            (200u)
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

static void enter_unload(uint8_t dest, uint32_t now_ms)
{
    s_state = COMP_STATE_UNLOAD;
    s_dest = dest;
    s_state_since_ms = now_ms;
    s_permit = 0;
    s_dump = 1; /* valve A stays on during unload, closed when it ends */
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
}

static void service_edge_reset(void)
{
    s_fault_dry = 0;
    s_fault_temp = 0;
    s_attempts = 0;
    s_run_accum_ms = 0;
    s_react_done = 0;
    if (s_state == COMP_STATE_FAULT) {
        s_state = COMP_STATE_OFF;
        s_state_since_ms = link_uptime_ms();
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
    s_recv_cnt = g_adc[12];  /* P_RECEIVER */
    s_vcar_mv = g_vcar_mv;

    if (tc <= COMP_TEMP_MIN_COUNTS || tc >= COMP_TEMP_MAX_COUNTS) {
        s_temp_valid = 0;
        s_fault_temp = 1; /* open/short is unambiguous: fault immediately */
    } else {
        s_temp_valid = 1;
        s_temp_x10 = temp_x10_from_counts(tc);
        if (s_temp_x10 >= s_temp_stop_x10) {
            s_temp_inhibit = 1;
        } else if (s_temp_x10 <= s_temp_restart_x10) {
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
        service_edge_reset();
    }
    s_service_prev = service_now;
    led_service_set(service_now);

    if ((uint32_t)(now - s_last_sample_ms) >= COMP_SAMPLE_MS) {
        s_last_sample_ms = now;
        sample_sensors();
    }

    uint8_t req_eff = (uint8_t)(s_req || valves_remote_comp_request());

    switch (s_state) {
    case COMP_STATE_OFF:
        if (req_eff && !s_inhibit && !s_fault_dry && !s_fault_temp && s_temp_valid &&
            !s_temp_inhibit && s_vcar_mv >= COMP_VCAR_PERMIT_MV &&
            s_recv_cnt < COMP_PRESS_REQ_COUNTS) {
            enter_run(now);
        }
        break;

    case COMP_STATE_RUN:
        if (s_recv_cnt < COMP_PRESS_FULL_COUNTS) {
            s_run_accum_ms += dt;
            s_full_cnt = 0;
        } else if (++s_full_cnt >= 2u) {
            s_attempts = 0; /* tank filled: pressure switch opened */
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (s_temp_valid && s_temp_x10 >= s_temp_stop_x10) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (s_vcar_mv < COMP_VCAR_REVOKE_MV) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (!req_eff || s_inhibit) {
            enter_unload(COMP_STATE_OFF, now);
            break;
        }
        if (!s_dry_checked && (uint32_t)(now - s_run_start_ms) >= COMP_DRYRUN_WINDOW_MS) {
            s_dry_checked = 1;
            uint32_t rise = (s_recv_cnt >= s_press_start) ? (s_recv_cnt - s_press_start) : 0u;
            if (s_recv_cnt < COMP_PRESS_LOW_COUNTS && rise < COMP_PRESS_RISE_MIN) {
                s_attempts++;
                if (s_attempts >= COMP_DRYRUN_MAX_ATTEMPTS) {
                    s_fault_dry = 1;
                    enter_unload(COMP_STATE_FAULT, now);
                } else {
                    enter_unload(COMP_STATE_COOLDOWN, now);
                }
                break;
            }
        }
        if ((uint32_t)(now - s_run_start_ms) >= COMP_RUN_MAX_MS &&
            s_recv_cnt < COMP_PRESS_FULL_COUNTS) {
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
