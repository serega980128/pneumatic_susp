#include "settings.h"
#include "journal.h"
#include "link.h"
#include <stddef.h>
#include <string.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define FLASH_KEYR   REG32(0x40022008u)
#define FLASH_SR     REG32(0x40022010u)
#define FLASH_CR     REG32(0x40022014u)
#define FCR_PG       (1u << 0)
#define FCR_PER      (1u << 1)
#define FCR_PNB_MSK  (0x7Fu << 3)
#define FCR_STRT     (1u << 16)
#define FCR_LOCK     (1u << 31)
#define FSR_EOP      (1u << 0)
#define FSR_BSY      (1u << 16)
#define FSR_ERR_MSK  0x43FAu
#define PAGE0_ADDR   0x0801F000u
#define PAGE1_ADDR   0x0801F800u
#define PAGE0_NUM    62u
#define PAGE1_NUM    63u
#define SET_MAGIC    0x53544131u /* "STA1" */
#define SET_VERSION  2u

/* VAG valve-block pressure sensor (built-in, X16): 0.25..4.75 V = 0..16 bar
 * gauge, ratiometric 5 V. Input divider R27 5.6k / R30 10k -> 0.641:
 * raw = Vsens * 0.641 * 4095 / 3.3 = 795.45 * Vsens.
 * 0 bar -> 0.25 V -> 199 counts; 16 bar -> 4.75 V -> 3778 counts;
 * scale_x100 = (3778 - 199) / 16 * 100 = 22369 (exact 22372). */
#define VAG_RX_PRESSURE_ZERO_RAW   (199u)
#define VAG_RX_PRESSURE_SCALE_X100 (22372u)

/* Pre-v2 layout, kept only to migrate v1 pages (raw ranges + comp temp). */
typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;
    uint32_t crc;
    uint16_t calibrated;
    uint16_t active_profile;
    uint16_t height_min[4];
    uint16_t height_max[4];
    uint16_t press_zero[4];
    uint16_t press_scale[4];
    uint16_t prof_height[4][4];
    uint16_t prof_press[4][4];
    uint32_t power_cycles;
    uint16_t reserved[16];
} settings_v1_t;

static settings_t s_set;

static uint32_t crc32_calc(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
    return crc ^ 0xFFFFFFFFu;
}

static int flash_wait_ready(void)
{
    uint32_t t = 2000000u;
    while ((FLASH_SR & FSR_BSY) != 0u) {
        if (--t == 0u) return 0;
    }
    return 1;
}

static int flash_ok(void)
{
    return (FLASH_SR & FSR_ERR_MSK) == 0u;
}

static void flash_clear(void)
{
    FLASH_SR = FSR_EOP | FSR_ERR_MSK;
}

static void flash_unlock(void)
{
    if ((FLASH_CR & FCR_LOCK) != 0u) {
        FLASH_KEYR = 0x45670123u;
        FLASH_KEYR = 0xCDEF89ABu;
    }
}

static int flash_erase_page(uint32_t page_num)
{
    flash_unlock();
    flash_clear();
    if (!flash_wait_ready()) return 0;
    FLASH_CR &= ~FCR_PNB_MSK;
    FLASH_CR |= (page_num << 3);
    FLASH_CR |= FCR_PER;
    FLASH_CR |= FCR_STRT;
    (void)FLASH_CR;
    int ok = flash_wait_ready() && flash_ok();
    FLASH_CR &= ~FCR_PER;
    return ok;
}

static int flash_program_dword(uint32_t addr, uint64_t val)
{
    flash_unlock();
    if (!flash_wait_ready()) return 0;
    flash_clear();
    FLASH_CR |= FCR_PG;
    (void)FLASH_CR;
    *(volatile uint32_t *)addr = (uint32_t)val;
    *(volatile uint32_t *)(addr + 4u) = (uint32_t)(val >> 32);
    int ok = flash_wait_ready() && flash_ok();
    FLASH_CR &= ~FCR_PG;
    return ok;
}

static int page_valid(const settings_t *s)
{
    if (s->magic != SET_MAGIC || s->version != SET_VERSION) {
        return 0;
    }
    settings_t tmp = *s;
    tmp.crc = 0;
    return crc32_calc(&tmp, sizeof(tmp)) == s->crc;
}

static void settings_defaults(settings_t *s)
{
    memset(s, 0, sizeof(*s));
    s->magic = SET_MAGIC;
    s->version = SET_VERSION;
    s->seq = 0;
    s->calibrated = 0;
    s->active_profile = 1; /* NORMAL until calibrated otherwise */
    for (int c = 0; c < 4; c++) {
        s->height_min[c] = 0;
        s->height_max[c] = 4095;
        s->press_zero[c] = 0;
        s->press_scale[c] = 100;
        s->prof_height[1][c] = 2048; /* NORMAL mid */
        s->prof_height[0][c] = 1024; /* LOW */
        s->prof_height[2][c] = 3072; /* OFFROAD */
        s->prof_height[3][c] = 2048; /* CUSTOM = NORMAL until tuned */
        s->prof_press[1][c] = 30;    /* 3.0 bar */
        s->height_norm[c] = 2048;
        s->prof_height_mm[0][c] = -25; /* LOW placeholder mm until wizard */
        s->prof_height_mm[1][c] = 0;   /* NORMAL placeholder */
        s->prof_height_mm[2][c] = 35;  /* OFFROAD placeholder */
        s->prof_height_mm[3][c] = 0;   /* CUSTOM placeholder */
    }
    s->calib_valid = 0;
    s->ctrl_deadband_mm = 5;
    s->svc_offset_mm = 0;
    s->ctrl_ramp_mm_s = 12;
    s->press_zero_rx = VAG_RX_PRESSURE_ZERO_RAW;
    s->press_scale_rx = VAG_RX_PRESSURE_SCALE_X100;
    for (int p = 0; p < 4; p++) {
        for (int c = 0; c < 4; c++) {
            s->prof_pasm_duty[p][c] = 50; /* mid duty default */
        }
    }
    s->ctrl_flags = 0; /* VAG mode off by default */
    s->power_cycles = 0;
    s->reserved[0] = 850u;  /* comp temp stop 85.0 C */
    s->reserved[1] = 600u;  /* comp temp restart 60.0 C */
    /* Speed thresholds for auto-profile switching (km/h) */
    s->reserved[SPD_THR_LO_NORMAL_UP]    = 10; /* LOW -> NORMAL */
    s->reserved[SPD_THR_LO_NORMAL_DN]    = 5;  /* NORMAL -> LOW */
    s->reserved[SPD_THR_NORMAL_OFFROAD_UP] = 40; /* NORMAL -> OFFROAD */
    s->reserved[SPD_THR_NORMAL_OFFROAD_DN] = 30; /* OFFROAD -> NORMAL */
    s->reserved[SPD_THR_OFFROAD_CUST_UP]   = 60; /* OFFROAD -> CUSTOM */
    s->reserved[SPD_THR_OFFROAD_CUST_DN]   = 50; /* CUSTOM -> OFFROAD */
    s->reserved[SPD_THR_LOCK]              = 30; /* lock threshold */
    s->reserved[SPD_THR_LOCK_HYST]         = 5;  /* lock hysteresis */
    s->crc = 0;
    s->crc = crc32_calc(s, sizeof(*s));
}

static int page_valid_v1(const settings_v1_t *s)
{
    if (s->magic != SET_MAGIC || s->version != 1u) {
        return 0;
    }
    settings_v1_t tmp = *s;
    tmp.crc = 0;
    return crc32_calc(&tmp, sizeof(tmp)) == s->crc;
}

/* v1 -> v2: keep raw ranges/pressures/comp-temp; mm points start unrecorded
 * (calibrated cleared) so the wizard must record them before control runs. */
static int settings_migrate_v1(void)
{
    const settings_v1_t *p0 = (const settings_v1_t *)PAGE0_ADDR;
    const settings_v1_t *p1 = (const settings_v1_t *)PAGE1_ADDR;
    int v0 = page_valid_v1(p0);
    int v1 = page_valid_v1(p1);
    const settings_v1_t *src = NULL;
    if (v0 && v1) {
        src = (p1->seq > p0->seq) ? p1 : p0;
    } else if (v1) {
        src = p1;
    } else if (v0) {
        src = p0;
    } else {
        return 0;
    }
    settings_defaults(&s_set);
    s_set.active_profile = src->active_profile;
    for (int c = 0; c < 4; c++) {
        s_set.height_min[c] = src->height_min[c];
        s_set.height_max[c] = src->height_max[c];
        s_set.height_norm[c] = src->prof_height[1][c]; /* v1 NORMAL counts */
        s_set.press_zero[c] = src->press_zero[c];
        s_set.press_scale[c] = src->press_scale[c];
    }
    memcpy(s_set.prof_height, src->prof_height, sizeof(s_set.prof_height));
    memcpy(s_set.prof_press, src->prof_press, sizeof(s_set.prof_press));
    memcpy(s_set.reserved, src->reserved, sizeof(s_set.reserved));
    s_set.power_cycles = src->power_cycles + 1u;
    (void)settings_save();
    return 1;
}

void settings_init(void)
{
    const settings_t *p0 = (const settings_t *)PAGE0_ADDR;
    const settings_t *p1 = (const settings_t *)PAGE1_ADDR;
    int v0 = page_valid(p0);
    int v1 = page_valid(p1);
    if (v0 && v1) {
        s_set = (p1->seq > p0->seq) ? *p1 : *p0;
    } else if (v1) {
        s_set = *p1;
    } else if (v0) {
        s_set = *p0;
    } else if (settings_migrate_v1()) {
        return; /* migrated in RAM and already saved as v2 */
    } else {
        /* Both pages invalid. First blank boot is normal, but if either page has
         * non-blank content, settings CRC is corrupted -> Cat II fault. */
        if (p0->magic != 0xFFFFFFFFu || p1->magic != 0xFFFFFFFFu) {
            link_error_raise(LINK_ERR_SETTINGS);
        }
        settings_defaults(&s_set);
        return;
    }
    s_set.power_cycles++;
    if (s_set.reserved[0] == 0u) { /* pre-F1 pages: fill comp temp defaults */
        s_set.reserved[0] = 850u;
        s_set.reserved[1] = 600u;
    }
}

const settings_t *settings_get(void)
{
    return &s_set;
}

uint8_t settings_save(void)
{
    const settings_t *p0 = (const settings_t *)PAGE0_ADDR;
    const settings_t *p1 = (const settings_t *)PAGE1_ADDR;
    int v0 = page_valid(p0);
    int v1 = page_valid(p1);
    uint32_t addr = PAGE0_ADDR;
    uint32_t page = PAGE0_NUM;
    uint32_t seq = 1;
    if (v0 && v1) {
        if (p1->seq >= p0->seq) { addr = PAGE0_ADDR; page = PAGE0_NUM; seq = p1->seq + 1u; }
        else { addr = PAGE1_ADDR; page = PAGE1_NUM; seq = p0->seq + 1u; }
    } else if (v1) {
        addr = PAGE0_ADDR; page = PAGE0_NUM; seq = p1->seq + 1u;
    } else if (v0) {
        addr = PAGE1_ADDR; page = PAGE1_NUM; seq = p0->seq + 1u;
    }
    s_set.seq = seq;
    s_set.crc = 0;
    s_set.crc = crc32_calc(&s_set, sizeof(s_set));
    if (!flash_erase_page(page)) {
        return 0;
    }
    const uint8_t *bytes = (const uint8_t *)&s_set;
    for (uint32_t off = 0; off + 8u <= sizeof(s_set); off += 8u) {
        uint64_t v = 0;
        memcpy(&v, bytes + off, 8);
        if (!flash_program_dword(addr + off, v)) {
            return 0;
        }
    }
    return page_valid((const settings_t *)addr) ? 1u : 0u;
}

uint8_t settings_set_comp_temp(int16_t stop_x10, int16_t restart_x10)
{
    if ((int16_t)s_set.reserved[0] == stop_x10 &&
        (int16_t)s_set.reserved[1] == restart_x10) {
        return 1u; /* unchanged: skip flash erase (wear guard) */
    }
    s_set.reserved[0] = (uint16_t)stop_x10;
    s_set.reserved[1] = (uint16_t)restart_x10;
    return settings_save();
}

void settings_factory_reset(void)
{
    settings_defaults(&s_set);
    (void)settings_save();
    journal_log(JEV_FACTORY_RESET, 0xFFu, 0u, 0u, 0u, 0u);
}

uint8_t settings_calib_corner_valid(uint8_t corner)
{
    if (corner > 3u) {
        return 0;
    }
    return (((s_set.calib_valid >> (corner * 3u)) & 0x7u) == 0x7u) ? 1u : 0u;
}

void settings_calib_set_point(uint8_t corner, uint8_t point, uint16_t raw, int16_t mm)
{
    if (corner > 3u || point > CALIB_PT_MAX) {
        return;
    }
    if (point == CALIB_PT_MIN) {
        s_set.height_min[corner] = raw;
        s_set.calib_mm_min[corner] = mm;
    } else if (point == CALIB_PT_NORM) {
        s_set.height_norm[corner] = raw;
        s_set.calib_mm_norm[corner] = mm;
    } else {
        s_set.height_max[corner] = raw;
        s_set.calib_mm_max[corner] = mm;
    }
    uint8_t was_cal = s_set.calibrated;
    s_set.calib_valid |= (uint16_t)(1u << (corner * 3u + point));
    s_set.calibrated = ((s_set.calib_valid & 0x0FFFu) == 0x0FFFu) ? 1u : 0u;
    (void)settings_save();
    journal_log(JEV_CALIB_POINT, corner, point, raw, (uint16_t)mm, s_set.calib_valid);
    if (!was_cal && s_set.calibrated) {
        journal_log(JEV_CALIB_COMPLETE, 0xFFu, s_set.calib_valid, 0u, 0u, 0u);
    }
}

void settings_set_press(uint8_t idx, uint16_t zero, uint16_t scale_x100)
{
    uint16_t *pz;
    uint16_t *ps;
    if (idx < 4u) {
        pz = &s_set.press_zero[idx];
        ps = &s_set.press_scale[idx];
    } else if (idx == 4u) {
        pz = &s_set.press_zero_rx;
        ps = &s_set.press_scale_rx;
    } else {
        return;
    }
    if (*pz == zero && *ps == scale_x100) {
        return; /* unchanged: skip flash erase (wear guard) */
    }
    *pz = zero;
    *ps = scale_x100;
    (void)settings_save();
}

uint8_t settings_set_active_profile(uint8_t profile)
{
    if (profile > 3u || s_set.active_profile == profile) {
        return 0;
    }
    uint8_t old_p = s_set.active_profile;
    s_set.active_profile = profile;
    (void)settings_save();
    journal_log(JEV_PROFILE_CHANGE, 0xFFu, old_p, profile, 0u, 0u);
    return 1;
}

void settings_set_ctrl_params(uint16_t deadband_mm, uint16_t ramp_mm_s)
{
    if (s_set.ctrl_deadband_mm == deadband_mm && s_set.ctrl_ramp_mm_s == ramp_mm_s) {
        return;
    }
    s_set.ctrl_deadband_mm = deadband_mm;
    s_set.ctrl_ramp_mm_s = ramp_mm_s;
    (void)settings_save();
}

void settings_set_service_offset(int16_t offset_mm)
{
    if (s_set.svc_offset_mm == offset_mm) {
        return;
    }
    s_set.svc_offset_mm = offset_mm;
    (void)settings_save();
}

void settings_set_sim_flags(uint8_t flags)
{
    uint16_t v = (uint16_t)((s_set.ctrl_flags & ~0x3u) | (flags & 0x3u));
    if (v == s_set.ctrl_flags) {
        return;
    }
    s_set.ctrl_flags = v;
    (void)settings_save();
}

void settings_set_sim_plant(uint8_t on)
{
    uint16_t v = on ? (uint16_t)(s_set.ctrl_flags | SETTINGS_CTRL_SIM_PLANT)
                    : (uint16_t)(s_set.ctrl_flags & ~SETTINGS_CTRL_SIM_PLANT);
    if (v == s_set.ctrl_flags) {
        return;
    }
    s_set.ctrl_flags = v;
    (void)settings_save();
}

uint8_t settings_set_profile_height_mm(uint8_t profile, uint8_t corner, int16_t mm)
{
    if (profile > 3u || corner > 3u) {
        return 0;
    }
    if (s_set.prof_height_mm[profile][corner] == mm) {
        return 1u; /* unchanged: skip flash erase (wear guard) */
    }
    s_set.prof_height_mm[profile][corner] = mm;
    return settings_save();
}

uint8_t settings_set_profile_pasm_duty(uint8_t profile, uint8_t corner, uint16_t duty_pct)
{
    if (profile > 3u || corner > 3u) {
        return 0;
    }
    if (duty_pct > 100u) {
        duty_pct = 100u;
    }
    if (s_set.prof_pasm_duty[profile][corner] == duty_pct) {
        return 1u; /* unchanged: skip flash erase (wear guard) */
    }
    s_set.prof_pasm_duty[profile][corner] = duty_pct;
    return settings_save();
}

void settings_set_vag_mode(uint8_t on)
{
    uint16_t v = on ? (uint16_t)(s_set.ctrl_flags | SETTINGS_CTRL_VAG_MODE)
                    : (uint16_t)(s_set.ctrl_flags & ~SETTINGS_CTRL_VAG_MODE);
    if (v == s_set.ctrl_flags) {
        return;
    }
    s_set.ctrl_flags = v;
    (void)settings_save();
    journal_log(on ? JEV_VAG_MODE_ON : JEV_VAG_MODE_OFF, 0xFFu, 0u, 0u, 0u, 0u);
}

uint8_t settings_vag_mode(void)
{
    return (s_set.ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
}

void settings_set_speed_thr(uint8_t idx, uint16_t kmh)
{
    if (idx < 2 || idx > 9) {
        return;
    }
    if (s_set.reserved[idx] == kmh) {
        return; /* unchanged */
    }
    s_set.reserved[idx] = kmh;
    (void)settings_save();
}

uint16_t settings_get_speed_thr(uint8_t idx)
{
    if (idx < 2 || idx > 9) {
        return 0;
    }
    return s_set.reserved[idx];
}
