#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdint.h>

/* Master copy of profiles/calibration on STM32 flash (2 pages, CRC+seq).
   Pages: 62 @0x0801F000, 63 @0x0801F800 (app linker LENGTH ends before them).
   sizeof(settings_t) MUST stay a multiple of 8 (8-byte flash programming). */
#define CALIB_PT_MIN  0u
#define CALIB_PT_NORM 1u
#define CALIB_PT_MAX  2u

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;
    uint32_t crc;              /* over whole struct with crc=0 */
    uint16_t calibrated;       /* 1 = all corners have min+norm+max points */
    uint16_t active_profile;   /* 0..3 */
    uint16_t height_min[4];    /* ADC counts, corners FL FR RL RR */
    uint16_t height_max[4];
    uint16_t press_zero[4];    /* ADC counts at 0 bar */
    uint16_t press_scale[4];   /* counts per bar x100 */
    uint16_t prof_height[4][4]; /* [profile][corner] target ADC counts (v1 legacy) */
    uint16_t prof_press[4][4];  /* [profile][corner] target bar x10 */
    /* --- v2: calibration points + mm profiles + classic control params --- */
    uint16_t height_norm[4];   /* ADC counts at NORMAL point */
    int16_t calib_mm_min[4];   /* mm at height_min */
    int16_t calib_mm_norm[4];  /* mm at NORMAL point (tape-measured) */
    int16_t calib_mm_max[4];   /* mm at height_max */
    int16_t prof_height_mm[4][4]; /* [profile][corner] target mm (wizard-set) */
    uint16_t prof_pasm_duty[4][4]; /* [profile][corner] PASM duty % (F4) */
    uint16_t calib_valid;      /* bit (corner*3+point): point recorded */
    uint16_t ctrl_deadband_mm; /* classic control deadband, mm */
    uint16_t ctrl_ramp_mm_s;   /* profile target slew, mm/s */
    uint16_t press_zero_rx;    /* receiver pressure zero counts */
    uint16_t press_scale_rx;   /* receiver counts per bar x100 */
    uint16_t ctrl_flags;       /* bit0: sim plant, bit1: VAG mode (F3) */
    int16_t svc_offset_mm;     /* SERVICE height = NORMAL + this offset, mm */
    uint16_t pad2[1];
    uint32_t power_cycles;
    uint16_t reserved[16]; /* [0]=comp temp stop x10C, [1]=comp temp restart x10C */
} settings_t;

void settings_init(void);
const settings_t *settings_get(void);
uint8_t settings_save(void);
uint8_t settings_set_comp_temp(int16_t stop_x10, int16_t restart_x10);
void settings_factory_reset(void);
/* Record one calibration point (raw counts + tape mm); updates validity and
 * the global calibrated flag, then saves. corner 0..3 = FL FR RL RR. */
void settings_calib_set_point(uint8_t corner, uint8_t point, uint16_t raw, int16_t mm);
uint8_t settings_calib_corner_valid(uint8_t corner);
uint8_t settings_set_profile_height_mm(uint8_t profile, uint8_t corner, int16_t mm);
uint8_t settings_set_profile_pasm_duty(uint8_t profile, uint8_t corner, uint16_t duty_pct); /* saves on change */
#define SETTINGS_CTRL_SIM_PLANT (1u << 0) /* virtual bench: sim module owns g_adc */
#define SETTINGS_CTRL_VAG_MODE  (1u << 1) /* VAG valve block mode (F3) */
void settings_set_vag_mode(uint8_t on); /* saves on change */
#define SETTINGS_CTRL_SIM_LIFT  (1u << 2) /* sim only: corners unloaded (lift) */
void settings_set_sim_plant(uint8_t on);
void settings_set_sim_flags(uint8_t flags); /* bits 0..1 above */
/* idx 0..3 = corner pressure FL FR RL RR, 4 = receiver. Saves on change. */
void settings_set_press(uint8_t idx, uint16_t zero, uint16_t scale_x100);
uint8_t settings_set_active_profile(uint8_t profile); /* 0..3, saves on change */
void settings_set_ctrl_params(uint16_t deadband_mm, uint16_t ramp_mm_s); /* saves on change */
void settings_set_service_offset(int16_t offset_mm); /* saves on change */

/* Speed thresholds for auto-profile switching (reserved[2..9]).
 * All in km/h. Up/down thresholds provide hysteresis. */
#define SPD_THR_LO_NORMAL_UP    2   /* LOW -> NORMAL */
#define SPD_THR_LO_NORMAL_DN    3   /* NORMAL -> LOW */
#define SPD_THR_NORMAL_OFFROAD_UP 4 /* NORMAL -> OFFROAD */
#define SPD_THR_NORMAL_OFFROAD_DN 5 /* OFFROAD -> NORMAL */
#define SPD_THR_OFFROAD_CUST_UP   6 /* OFFROAD -> CUSTOM */
#define SPD_THR_OFFROAD_CUST_DN   7 /* CUSTOM -> OFFROAD */
#define SPD_THR_LOCK              8 /* > this = lock profile (default 30) */
#define SPD_THR_LOCK_HYST         9 /* lock hysteresis */

void settings_set_speed_thr(uint8_t idx, uint16_t kmh); /* saves on change */
uint16_t settings_get_speed_thr(uint8_t idx);

#endif
