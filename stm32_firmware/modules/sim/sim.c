#include "sim.h"
#include "compressor.h"
#include "link.h"
#include "settings.h"
#include "valves.h"

extern uint16_t g_adc[13];
extern uint16_t g_vcar_mv;

/* Mux channels: heights FL2 FR0 RL3 RR1, pressures FL6 FR4 RL7 RR5, recv 12. */
static const uint8_t s_height_ch[4] = { 2u, 0u, 3u, 1u };
static const uint8_t s_press_ch[4] = { 6u, 4u, 7u, 5u };
#define CH_RECEIVER 12u

#define H_MIN_MM       60.0f
#define H_MAX_MM       300.0f
#define RECV_CAP_BAR   16.0f
#define RECV_FILL_BS   1.1f  /* bar/s while compressor runs */
#define RECV_DRAIN_BS  0.35f /* bar/s per filling corner */
#define FILL_RATE_MM_S 9.0f
#define VENT_RATE_MM_S 8.0f
#define NOISE_COUNTS   3

/* Nominal sensor points when no calibration recorded: 100/180/270 mm. */
static const uint16_t s_nom_raw[3] = { 700u, 2048u, 3400u };
static const int16_t s_nom_mm[3] = { 100, 180, 270 };

typedef struct {
    float h_mm;
    float p_bar;
} corner_plant_t;

static corner_plant_t s_c[4];
static float s_recv_bar;
static uint32_t s_last_ms;
static uint32_t s_lcg;
static uint8_t s_inited;

static int16_t noise_counts(void)
{
    s_lcg = s_lcg * 1103515245u + 12345u;
    return (int16_t)((int32_t)((s_lcg >> 16) % 7u) - NOISE_COUNTS);
}

static float fclamp(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

/* Sensor counts from plant mm: piecewise linear over the learned points
 * (or nominal), EXTRAPOLATED past the end points like a real sensor —
 * clamping would hide travel near the stops and stall detection would
 * fire falsely at cycle start. */
static uint16_t mm_to_raw(uint8_t corner, float h_mm)
{
    const settings_t *st = settings_get();
    uint16_t r[3];
    int16_t m[3];
    if (settings_calib_corner_valid(corner)) {
        r[0] = st->height_min[corner];
        r[1] = st->height_norm[corner];
        r[2] = st->height_max[corner];
        m[0] = st->calib_mm_min[corner];
        m[1] = st->calib_mm_norm[corner];
        m[2] = st->calib_mm_max[corner];
    } else {
        for (int i = 0; i < 3; i++) {
            r[i] = s_nom_raw[i];
            m[i] = s_nom_mm[i];
        }
    }
    /* sort by mm ascending (either sensor polarity), two bubble passes */
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < 2; i++) {
            if (m[i] > m[i + 1]) {
                uint16_t tr = r[i];
                r[i] = r[i + 1];
                r[i + 1] = tr;
                int16_t tm = m[i];
                m[i] = m[i + 1];
                m[i + 1] = tm;
            }
        }
    }
    int seg = 0;
    if (h_mm >= (float)m[1]) {
        seg = 1;
    }
    float dmm = (float)(m[seg + 1] - m[seg]);
    float raw = (dmm != 0.0f)
        ? (float)r[seg] + (h_mm - (float)m[seg]) * (float)((int32_t)r[seg + 1] - (int32_t)r[seg]) / dmm
        : (float)r[seg];
    if (raw < 0.0f) {
        raw = 0.0f;
    } else if (raw > 4095.0f) {
        raw = 4095.0f;
    }
    return (uint16_t)(raw + 0.5f);
}

static uint16_t bar_to_raw(float bar, uint16_t zero, uint16_t scale_x100)
{
    if (scale_x100 == 0u) {
        return zero;
    }
    int32_t v = (int32_t)zero + (int32_t)(bar * (float)scale_x100 / 100.0f);
    if (v < 0) {
        v = 0;
    } else if (v > 4095) {
        v = 4095;
    }
    return (uint16_t)v;
}

static uint16_t with_noise(uint16_t counts)
{
    int32_t v = (int32_t)counts + noise_counts();
    if (v < 0) {
        v = 0;
    } else if (v > 4095) {
        v = 4095;
    }
    return (uint16_t)v;
}

void sim_init(void)
{
    s_inited = 0;
    s_last_ms = link_uptime_ms();
    s_lcg = 0x12345678u;
}

void sim_poll(uint32_t now_ms)
{
    const settings_t *st = settings_get();
    if ((st->ctrl_flags & SETTINGS_CTRL_SIM_PLANT) == 0u) {
        s_inited = 0; /* re-enable restarts the plant from a known state */
        return;
    }
    if (!s_inited) {
        static const float h0[4] = { 182.0f, 178.0f, 184.0f, 180.0f }; /* FL FR RL RR */
        for (int c = 0; c < 4; c++) {
            s_c[c].h_mm = h0[c];
            s_c[c].p_bar = 0.3f + (h0[c] - 60.0f) * 0.02f;
        }
        s_recv_bar = 11.0f;
        s_last_ms = now_ms;
        s_inited = 1;
    }
    float dt = (float)(now_ms - s_last_ms) / 1000.0f;
    s_last_ms = now_ms;
    if (dt > 0.5f) {
        dt = 0.5f;
    }
    if (dt <= 0.0f) {
        return;
    }
    uint8_t ea = valves_eff_a();
    uint8_t eb = valves_eff_b();
    uint8_t vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
    uint8_t recv_open = (uint8_t)((eb & 0x08u) != 0u); /* GPB3 EXIT_AIR_VAG */
    uint8_t atmo_open = (uint8_t)((eb & 0x02u) != 0u); /* GPB1 EXIT_AIR_EXTERNAL */
    uint8_t comp_run = (compressor_state() == COMP_STATE_RUN && compressor_valve_a()) ? 1u : 0u;
    if (comp_run && (!vag || recv_open)) {
        s_recv_bar += RECV_FILL_BS * dt;
    }
    s_recv_bar = fclamp(s_recv_bar - 0.01f * dt, 0.0f, RECV_CAP_BAR);

    float dh[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    uint8_t up[4] = { 0, 0, 0, 0 };
    uint8_t dn[4] = { 0, 0, 0, 0 };
    for (int c = 0; c < 4; c++) {
        if (vag) {
            /* VAG: corner fill valves are GPA0/2/4/6 (even bits); the
             * pneumatic direction comes from GPB3 (receiver) / GPB1 (atmo). */
            uint8_t corner = (uint8_t)((ea >> (2 * c)) & 1u);
            up[c] = (uint8_t)(corner && recv_open);
            dn[c] = (uint8_t)(corner && atmo_open);
        } else {
            up[c] = (uint8_t)((ea >> (2 * c)) & 1u);
            dn[c] = (uint8_t)((ea >> (2 * c + 1)) & 1u);
        }
        float pc = s_c[c].p_bar;
        if (up[c] && s_recv_bar > pc) {
            float frac = (s_recv_bar - pc) / 1.5f;
            if (frac > 1.0f) {
                frac = 1.0f;
            }
            dh[c] += FILL_RATE_MM_S * frac * dt;
            s_recv_bar -= RECV_DRAIN_BS * frac * dt;
            pc += (s_recv_bar - pc) * dt * 1.2f;
        }
        if (dn[c]) {
            float frac = pc / 2.0f;
            if (frac > 1.0f) {
                frac = 1.0f;
            }
            dh[c] -= VENT_RATE_MM_S * frac * dt;
            pc += (0.2f - pc) * dt * 1.5f;
        }
        s_c[c].p_bar = fclamp(pc, 0.0f, RECV_CAP_BAR);
    }
    /* Axle cross-talk: filling one corner unloads its axle mate a little. */
    float adj[4];
    for (int c = 0; c < 4; c++) {
        adj[c] = dh[c] - 0.25f * dh[c ^ 1];
    }
    uint8_t lift = (st->ctrl_flags & SETTINGS_CTRL_SIM_LIFT) ? 1u : 0u;
    for (int c = 0; c < 4; c++) {
        float nh = fclamp(s_c[c].h_mm + adj[c], H_MIN_MM, H_MAX_MM);
        s_c[c].h_mm = nh;
        /* air-spring load; on the virtual lift corners hang unloaded (~atm) */
        float p_target = lift ? 0.25f : (0.3f + (nh - 60.0f) * 0.02f);
        s_c[c].p_bar = fclamp(s_c[c].p_bar + (p_target - s_c[c].p_bar) * dt * 0.5f,
                              0.0f, RECV_CAP_BAR);
    }
    s_recv_bar = fclamp(s_recv_bar, 0.0f, RECV_CAP_BAR);

    for (int c = 0; c < 4; c++) {
        g_adc[s_height_ch[c]] = with_noise(mm_to_raw((uint8_t)c, s_c[c].h_mm));
        g_adc[s_press_ch[c]] = with_noise(bar_to_raw(s_c[c].p_bar, st->press_zero[c], st->press_scale[c]));
    }
    /* VAG: the single gallery sensor sees receiver pressure only when the
     * receiver valve GPB3 is open; with it closed the gallery is unpressurised. */
    float rx_sens_bar = (vag && !recv_open) ? 0.0f : s_recv_bar;
    g_adc[CH_RECEIVER] = with_noise(bar_to_raw(rx_sens_bar, st->press_zero_rx, st->press_scale_rx));
    g_vcar_mv = 14000u; /* virtual board net: passes Vcar gates on the bench */
}
