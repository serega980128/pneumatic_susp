#include "control.h"
#include "compressor.h"
#include "link.h"
#include "service.h"
#include "settings.h"
#include "valves.h"
#include "fdcan.h"
#include "journal.h"
#include <string.h>

extern uint16_t g_adc[13];
extern uint16_t g_vcar_mv;

/* Mux channels (io.xlsx / web adcDef): heights FL2 FR0 RL3 RR1,
 * corner pressures FL6 FR4 RL7 RR5, receiver pressure 12. */
static const uint8_t s_height_ch[4] = { 2u, 0u, 3u, 1u };
static const uint8_t s_press_ch[4] = { 6u, 4u, 7u, 5u }; /* FL FR RL RR */

#define POLL_MS        100u
#define PULSE_ON_MS    250u /* max continuous valve pulse (anti cross-load) */
#define PULSE_OFF_MS   250u
#define VCAR_MIN_MV    10000u /* starter sag: no auto control below 10 V */
#define RANGE_MARGIN   100u   /* counts beyond learned range -> HEIGHT_RANGE */

/* VAG mode pressure measurement timing */
#define VAG_PRESS_MEASURE_MS   (200u)  /* hold fill valve open to read gallery pressure */
#define VAG_PRESS_SETTLE_MS    (50u)   /* settle time after opening fill valve */
#define VAG_PRESS_PERIOD_MS    (3000u) /* refresh cached corner/system pressure */

typedef struct {
    int32_t slew_x10;     /* ramped target, mm x10 */
    uint32_t drive_until;
    uint32_t pause_until;
    uint8_t driving;
} corner_state_t;

typedef enum {
    VAG_PRESS_IDLE,
    VAG_PRESS_OPENING,      /* opening fill valve, waiting settle */
    VAG_PRESS_READING,      /* reading pressure */
    VAG_PRESS_CLOSING,      /* closing fill valve */
    VAG_PRESS_COMPLETE      /* all 4 corners measured */
} vag_press_phase_t;

typedef struct {
    vag_press_phase_t phase;
    uint8_t corner;         /* which corner being measured (0..3) */
    uint32_t until_ms;      /* phase end time */
    uint16_t press_counts[4]; /* cached pressure readings per corner */
    uint8_t valid[4];       /* which corners have valid readings */
} vag_press_state_t;

static corner_state_t s_st[4];
static uint32_t s_last_ms;
static uint8_t s_was_active;
static uint8_t s_comp_asserted;
static uint8_t s_slew_init;
static vag_press_state_t s_vag_press;
static uint32_t s_vag_press_done_ms;

static int32_t i32_abs(int32_t v)
{
    return (v < 0) ? -v : v;
}

static void swap16(uint16_t *a, uint16_t *b)
{
    uint16_t t = *a;
    *a = *b;
    *b = t;
}

static void swap_mm(int16_t *a, int16_t *b)
{
    int16_t t = *a;
    *a = *b;
    *b = t;
}

/* Load the 3 learned points, sorted ascending by raw counts. */
static void points_by_raw(const settings_t *st, uint8_t c, uint16_t raw[3], int16_t mm[3])
{
    raw[0] = st->height_min[c];
    raw[1] = st->height_norm[c];
    raw[2] = st->height_max[c];
    mm[0] = st->calib_mm_min[c];
    mm[1] = st->calib_mm_norm[c];
    mm[2] = st->calib_mm_max[c];
    if (raw[0] > raw[1]) { swap16(&raw[0], &raw[1]); swap_mm(&mm[0], &mm[1]); }
    if (raw[1] > raw[2]) { swap16(&raw[1], &raw[2]); swap_mm(&mm[1], &mm[2]); }
    if (raw[0] > raw[1]) { swap16(&raw[0], &raw[1]); swap_mm(&mm[0], &mm[1]); }
}

int16_t control_height_mm_x10(uint8_t corner, uint16_t raw)
{
    if (corner > 3u) {
        return 0;
    }
    uint16_t r[3];
    int16_t m[3];
    points_by_raw(settings_get(), corner, r, m);
    if (raw <= r[0]) {
        return (int16_t)(m[0] * 10);
    }
    if (raw >= r[2]) {
        return (int16_t)(m[2] * 10);
    }
    int seg = (raw < r[1]) ? 0 : 1;
    if (r[seg + 1] == r[seg]) {
        return (int16_t)(m[seg] * 10);
    }
    int32_t num = (int32_t)(raw - r[seg]) * (int32_t)(m[seg + 1] - m[seg]) * 10;
    return (int16_t)((int32_t)m[seg] * 10 + num / (int32_t)(r[seg + 1] - r[seg]));
}

uint16_t control_height_raw_from_mm_x10(uint8_t corner, int16_t mm_x10)
{
    if (corner > 3u) {
        return 0;
    }
    const settings_t *st = settings_get();
    uint16_t r[3] = { st->height_min[corner], st->height_norm[corner], st->height_max[corner] };
    int16_t m[3] = { st->calib_mm_min[corner], st->calib_mm_norm[corner], st->calib_mm_max[corner] };
    if (m[0] > m[1]) { swap16(&r[0], &r[1]); swap_mm(&m[0], &m[1]); }
    if (m[1] > m[2]) { swap16(&r[1], &r[2]); swap_mm(&m[1], &m[2]); }
    if (m[0] > m[1]) { swap16(&r[0], &r[1]); swap_mm(&m[0], &m[1]); }
    if (mm_x10 <= m[0] * 10) {
        return r[0];
    }
    if (mm_x10 >= m[2] * 10) {
        return r[2];
    }
    int seg = ((int32_t)mm_x10 < (int32_t)m[1] * 10) ? 0 : 1;
    int32_t dmm = (int32_t)(m[seg + 1] - m[seg]) * 10;
    if (dmm == 0) {
        return r[seg];
    }
    int32_t num = ((int32_t)mm_x10 - (int32_t)m[seg] * 10) * (int32_t)((int32_t)r[seg + 1] - (int32_t)r[seg]);
    return (uint16_t)((int32_t)r[seg] + num / dmm);
}

static int16_t press_bar_x10(uint16_t raw, uint16_t zero, uint16_t scale_x100)
{
    if (scale_x100 == 0u) {
        return 0;
    }
    int32_t v = ((int32_t)raw - (int32_t)zero) * 1000 / (int32_t)scale_x100;
    if (v > 2000) {
        v = 2000;
    } else if (v < -500) {
        v = -500;
    }
    return (int16_t)v;
}

int16_t control_press_bar_x10(uint8_t corner, uint16_t raw)
{
    if (corner > 3u) {
        return 0;
    }
    const settings_t *st = settings_get();
    return press_bar_x10(raw, st->press_zero[corner], st->press_scale[corner]);
}

/* In VAG mode, all corners share system pressure (receiver / gallery).
 * Returns system pressure in bar x10. Uses cached readings from pressure
 * measurement sequence. If no valid cached reading, falls back to live ADC. */
int16_t control_press_sys_bar_x10(void)
{
    const settings_t *st = settings_get();
    uint8_t vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
    if (!vag) return 0;
    /* In VAG mode, control_poll sequences through all 4 corners measuring pressure.
     * The last valid reading is used for control. Since all corners share gallery,
     * any valid reading represents system pressure. */
    for (int c = 3; c >= 0; c--) {
        if (s_vag_press.valid[c]) {
            return press_bar_x10(s_vag_press.press_counts[c], st->press_zero_rx, st->press_scale_rx);
        }
    }
    /* Fallback: live reading (only valid if a fill valve is currently open) */
    return press_bar_x10(g_adc[12], st->press_zero_rx, st->press_scale_rx);
}

/* VAG mode: measure pressure at specific corner by opening its fill valve.
 * Call repeatedly during control_poll. Returns 1 when all 4 corners measured. */
static uint8_t vag_pressure_measure(uint32_t now_ms)
{
    const settings_t *st = settings_get();
    uint8_t vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
    if (!vag) return 1; /* not in VAG mode */

    switch (s_vag_press.phase) {
    case VAG_PRESS_IDLE:
        /* Only start when every valve is closed (valve+wait+read+close). */
        if (valves_eff_a() != 0u || valves_eff_b() != 0u || valves_vag_rx_sampling()) {
            return 0;
        }
        /* Start measuring next corner that needs update */
        for (int c = 0; c < 4; c++) {
            if (!s_vag_press.valid[c]) {
                s_vag_press.phase = VAG_PRESS_OPENING;
                s_vag_press.corner = (uint8_t)c;
                s_vag_press.until_ms = now_ms + VAG_PRESS_SETTLE_MS;
                /* Open fill valve for this corner */
                valves_vag_set((vag_valve_t)c, 1); /* 0=FL, 1=FR, 2=RL, 3=RR */
                return 0;
            }
        }
        /* All corners measured */
        s_vag_press.phase = VAG_PRESS_COMPLETE;
        s_vag_press_done_ms = now_ms;
        return 1;

    case VAG_PRESS_OPENING:
        if ((int32_t)(now_ms - s_vag_press.until_ms) >= 0) {
            /* Settled, read pressure from receiver/gallery (ADC ch12) */
            s_vag_press.phase = VAG_PRESS_READING;
            s_vag_press.until_ms = now_ms + VAG_PRESS_MEASURE_MS;
        }
        return 0;

    case VAG_PRESS_READING:
        if ((int32_t)(now_ms - s_vag_press.until_ms) >= 0) {
            /* Reading done, close fill valve */
            uint8_t c = s_vag_press.corner;
            s_vag_press.press_counts[c] = g_adc[12];
            s_vag_press.valid[c] = 1;
            valves_vag_set((vag_valve_t)c, 0);
            s_vag_press.phase = VAG_PRESS_CLOSING;
            s_vag_press.until_ms = now_ms + 50; /* brief delay before next */
        }
        return 0;

    case VAG_PRESS_CLOSING:
        if ((int32_t)(now_ms - s_vag_press.until_ms) >= 0) {
            s_vag_press.phase = VAG_PRESS_IDLE;
        }
        return 0;

    case VAG_PRESS_COMPLETE:
        if ((uint32_t)(now_ms - s_vag_press_done_ms) >= VAG_PRESS_PERIOD_MS) {
            memset(s_vag_press.valid, 0, sizeof(s_vag_press.valid));
            s_vag_press.phase = VAG_PRESS_IDLE;
            s_vag_press.corner = 0;
        }
        return 1;
    }
    return 0;
}

int16_t control_press_rx_bar_x10(uint16_t raw)
{
    const settings_t *st = settings_get();
    return press_bar_x10(raw, st->press_zero_rx, st->press_scale_rx);
}

/* Vehicle speed from FDCAN (OBD-II or direct CAN learn).
 * Returns 0 if no CAN source active (treated as parked). */
static inline uint16_t control_speed_kmh(void)
{
    return fdcan_speed_kmh();
}

uint8_t control_calibration_allowed(void)
{
    uint8_t sim = (settings_get()->ctrl_flags & SETTINGS_CTRL_SIM_PLANT) ? 1u : 0u;
    return ((service_active() || sim) && control_speed_kmh() <= 30u) ? 1u : 0u;
}

void control_init(void)
{
    memset(s_st, 0, sizeof(s_st));
    memset(&s_vag_press, 0, sizeof(s_vag_press));
    s_last_ms = link_uptime_ms();
    s_was_active = 0;
    s_comp_asserted = 0;
    s_slew_init = 0;
}

static uint8_t manual_active(uint8_t c, const buttons_state_t *b)
{
    switch (c) {
    case 0: return (uint8_t)(b->up_fl | b->dn_fl | b->up_fax | b->dn_fax | b->up_all | b->dn_all);
    case 1: return (uint8_t)(b->up_fr | b->dn_fr | b->up_fax | b->dn_fax | b->up_all | b->dn_all);
    case 2: return (uint8_t)(b->up_rl | b->dn_rl | b->up_rax | b->dn_rax | b->up_all | b->dn_all);
    default: return (uint8_t)(b->up_rr | b->dn_rr | b->up_rax | b->dn_rax | b->up_all | b->dn_all);
    }
}

static uint8_t s_jrn_droop_mask;
static uint8_t s_jrn_range_mask;
static uint8_t s_jrn_inval_mask;
static uint32_t s_uv_since_ms;
static uint8_t s_uv_low;

void control_poll(uint32_t now_ms, const buttons_state_t *btns)
{
    if ((uint32_t)(now_ms - s_last_ms) < POLL_MS) {
        return;
    }
    uint32_t dt = now_ms - s_last_ms;
    s_last_ms = now_ms;
    /* Undervoltage monitor: stable <10 V for >5 s raises fault; short cranking
     * dips (<2 s) are ignored because the timer restarts when Vcar recovers. */
    if (g_vcar_mv < 10000u) {
        if (!s_uv_low) {
            s_uv_low = 1;
            s_uv_since_ms = now_ms;
        } else if ((uint32_t)(now_ms - s_uv_since_ms) >= 5000u) {
            link_error_raise(LINK_ERR_UNDERVOLTAGE);
        }
    } else if (g_vcar_mv >= 10500u) {
        s_uv_low = 0;
    }
    const settings_t *st = settings_get();
    uint8_t profile = (st->active_profile > 3u) ? 3u : (uint8_t)st->active_profile;
    uint8_t vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
    uint8_t active = (st->calibrated != 0u && g_vcar_mv >= VCAR_MIN_MV &&
                      compressor_state() != COMP_STATE_FAULT &&
                      (link_error_mask() & LINK_ERR_CAT2_SYS_MASK) == 0u) ? 1u : 0u;
    if (!active) {
        if (s_was_active) { /* hand valves back to manual cleanly */
            for (int c = 0; c < 4; c++) {
                valves_ctrl_set((corner_t)c, 0, 0);
                s_st[c].driving = 0;
            }
            if (s_comp_asserted) {
                compressor_request_set(0);
                s_comp_asserted = 0;
            }
            compressor_set_inhibit(0);
            s_was_active = 0;
            memset(&s_vag_press, 0, sizeof(s_vag_press));
        }
        return;
    }
    s_was_active = 1;
    if (!s_slew_init) {
        for (int c = 0; c < 4; c++) {
            s_st[c].slew_x10 = control_height_mm_x10((uint8_t)c, g_adc[s_height_ch[c]]);
        }
        s_slew_init = 1;
    }
    int32_t step = (int32_t)st->ctrl_ramp_mm_s * (int32_t)dt / 100; /* mm x10 per poll */
    int32_t err[4] = { 0, 0, 0, 0 };
    uint8_t ok[4] = { 0, 0, 0, 0 };
    uint8_t any_droop = 0;
    uint8_t need_drive = 0;
    for (int c = 0; c < 4; c++) {
        if (!settings_calib_corner_valid((uint8_t)c)) {
            link_error_raise(LINK_ERR_CALIB_INVALID);
            if (!(s_jrn_inval_mask & (1u << c))) {
                s_jrn_inval_mask |= (uint8_t)(1u << c);
                journal_log(JEV_CALIB_INVALID, (uint8_t)c, 0u, 0u, 0u, 0u);
            }
            if (s_st[c].driving) {
                valves_ctrl_set((corner_t)c, 0, 0);
                s_st[c].driving = 0;
            }
            continue;
        }
        s_jrn_inval_mask &= (uint8_t)~(1u << c);
        uint16_t r[3];
        int16_t m[3];
        points_by_raw(st, (uint8_t)c, r, m);
        uint16_t raw = g_adc[s_height_ch[c]];
        uint8_t at_extreme = (uint8_t)(raw <= r[0] || raw >= r[2]);
        /* Lift droop: corner at a travel extreme AND pressure ~ambient
         * (<=0.5 bar). Checked BEFORE the range gate: a corner hanging on
         * the lift sits beyond the learned raw range. */
        int16_t corner_press_x10 = vag ? control_press_sys_bar_x10()
                                       : control_press_bar_x10((uint8_t)c, g_adc[s_press_ch[c]]);
        if (at_extreme && corner_press_x10 <= 5) {
            link_error_raise(LINK_ERR_LIFT_DROOP);
            any_droop = 1;
            if (!(s_jrn_droop_mask & (1u << c))) {
                s_jrn_droop_mask |= (uint8_t)(1u << c);
                journal_log(JEV_LIFT_DROOP, (uint8_t)c, raw, (uint16_t)corner_press_x10, 0u, 0u);
            }
            if (s_st[c].driving) {
                valves_ctrl_set((corner_t)c, 0, 0);
                s_st[c].driving = 0;
            }
            continue;
        }
        s_jrn_droop_mask &= (uint8_t)~(1u << c);
        /* Range gate: a corner already at a travel extreme is not
         * range-invalid — control must be able to drive it back once
         * the droop ends (lift removed). */
        if (!at_extreme &&
            ((int32_t)raw < (int32_t)r[0] - (int32_t)RANGE_MARGIN ||
             (int32_t)raw > (int32_t)r[2] + (int32_t)RANGE_MARGIN)) {
            link_error_raise(LINK_ERR_HEIGHT_RANGE);
            if (!(s_jrn_range_mask & (1u << c))) {
                s_jrn_range_mask |= (uint8_t)(1u << c);
                journal_log(JEV_HEIGHT_RANGE, (uint8_t)c, raw, r[0], r[2], 0u);
            }
            if (s_st[c].driving) {
                valves_ctrl_set((corner_t)c, 0, 0);
                s_st[c].driving = 0;
            }
            continue;
        }
        s_jrn_range_mask &= (uint8_t)~(1u << c);
        ok[c] = 1;
        /* SERVICE holds NORMAL + offset only; speed profiles ignored there. */
        int32_t tgt_mm = service_active()
            ? (int32_t)st->prof_height_mm[1][c] + (int32_t)st->svc_offset_mm
            : (int32_t)st->prof_height_mm[profile][c];
        int32_t tgt = tgt_mm * 10;
        if (s_st[c].slew_x10 < tgt) {
            int32_t nv = s_st[c].slew_x10 + step;
            s_st[c].slew_x10 = (nv < tgt) ? nv : tgt;
        } else if (s_st[c].slew_x10 > tgt) {
            int32_t nv = s_st[c].slew_x10 - step;
            s_st[c].slew_x10 = (nv > tgt) ? nv : tgt;
        }
        err[c] = s_st[c].slew_x10 - control_height_mm_x10((uint8_t)c, raw);
    }
    /* VAG mode: measure corner pressure only when control is idle (all corners
     * within deadband), otherwise measurements would steal the drive pulses. */
    if (vag && !need_drive) {
        vag_pressure_measure(now_ms);
    }

    /* Auto-profile switching based on vehicle speed (F5).
     * Only when CAN source active and not in SERVICE. */
    if (!service_active() && fdcan_source() != FDCAN_SRC_NONE) {
        uint16_t speed = control_speed_kmh();
        uint16_t lock_thr = st->reserved[SPD_THR_LOCK];
        uint16_t lock_hyst = st->reserved[SPD_THR_LOCK_HYST];
        uint8_t new_profile = profile;

        /* Profile lock: above lock_thr, freeze at current profile */
        if (speed > lock_thr + lock_hyst) {
            /* locked - keep current profile */
        } else if (speed < lock_thr - lock_hyst) {
            /* Auto-switch with hysteresis */
            if (speed >= st->reserved[SPD_THR_OFFROAD_CUST_UP]) {
                new_profile = 3; /* CUSTOM */
            } else if (speed <= st->reserved[SPD_THR_OFFROAD_CUST_DN]) {
                if (speed >= st->reserved[SPD_THR_NORMAL_OFFROAD_UP]) {
                    new_profile = 2; /* OFFROAD */
                } else if (speed <= st->reserved[SPD_THR_NORMAL_OFFROAD_DN]) {
                    if (speed >= st->reserved[SPD_THR_LO_NORMAL_UP]) {
                        new_profile = 1; /* NORMAL */
                    } else if (speed <= st->reserved[SPD_THR_LO_NORMAL_DN]) {
                        new_profile = 0; /* LOW */
                    }
                }
            }

            if (new_profile != profile) {
                settings_set_active_profile(new_profile);
                profile = new_profile;
            }
        }
    }
    /* Axle error over valid corners only (coordination + trim).
     * In VAG mode, control is per-axle (FAX/RAX) — average error of axle corners. */
    int32_t axle_err[2] = { 0, 0 };
    uint8_t axle_cnt[2] = { 0, 0 };
    for (int c = 0; c < 4; c++) {
        if (ok[c]) {
            axle_err[c >> 1] += err[c];
            axle_cnt[c >> 1]++;
        }
    }
    for (int a = 0; a < 2; a++) {
        if (axle_cnt[a] > 0u) {
            axle_err[a] /= (int32_t)axle_cnt[a];
        }
    }
    int32_t db = (int32_t)st->ctrl_deadband_mm * 10;
    uint8_t meas_busy = (uint8_t)(vag &&
        ((s_vag_press.phase != VAG_PRESS_IDLE && s_vag_press.phase != VAG_PRESS_COMPLETE) ||
         valves_vag_rx_sampling()));
    uint8_t any_up = 0;
    for (int c = 0; c < 4; c++) {
        if (!ok[c]) {
            continue;
        }
        if (btns && manual_active((uint8_t)c, btns)) { /* manual owns this corner */
            s_st[c].driving = 0;
            continue;
        }
        int32_t ax = axle_err[c >> 1];
        uint8_t allow = (i32_abs(err[c]) > db &&
                         (i32_abs(ax) > db || i32_abs(err[c]) > 2 * db)) ? 1u : 0u;
        if (allow) {
            need_drive = 1;
        }
        if (meas_busy) {
            allow = 0; /* pressure sample in progress: keep corners closed */
        }
        uint8_t up = 0;
        uint8_t dn = 0;
        if (allow) {
            if (err[c] > 0) {
                up = 1;
            } else {
                dn = 1;
            }
            if (up) {
                any_up = 1;
            }
            if (!s_st[c].driving) {
                if ((int32_t)(now_ms - s_st[c].pause_until) >= 0) {
                    s_st[c].driving = 1;
                    s_st[c].drive_until = now_ms + PULSE_ON_MS;
                } else {
                    up = 0;
                    dn = 0;
                }
            }
            if (s_st[c].driving && (int32_t)(now_ms - s_st[c].drive_until) >= 0) {
                s_st[c].driving = 0;
                s_st[c].pause_until = now_ms + PULSE_OFF_MS;
                up = 0;
                dn = 0;
            }
        } else {
            s_st[c].driving = 0;
        }
        valves_ctrl_set((corner_t)c, up, dn);
    }
    compressor_set_inhibit(any_droop);
    if (any_up && !s_comp_asserted) {
        compressor_request_set(1);
        s_comp_asserted = 1;
    } else if (!any_up && s_comp_asserted) {
        compressor_request_set(0);
        s_comp_asserted = 0;
    }
}
