#include "link.h"
#include "led.h"
#include "buzzer.h"
#include "valves.h"
#include "compressor.h"
#include "pasm.h"
#include "settings.h"
#include "control.h"
#include "service.h"
#include "journal.h"
#include "fdcan.h"
#include "mpu6050.h"
#include "delay.h"
#include "uart3.h"
#define REG32_LK(addr) (*(volatile uint32_t *)(addr))
#define SYST_LOAD  REG32_LK(0xE000E014u)
#define SYST_VAL   REG32_LK(0xE000E018u)
#define SYST_CTRL  REG32_LK(0xE000E010u)
#define USART3_ISR_LK REG32_LK(0x4000481Cu)
#define USART3_ICR_LK REG32_LK(0x40004820u)

#include <stdint.h>

#define LINK_HEAD      (0xAAu)
#define LINK_TYPE_PING (1u)
#define LINK_TYPE_PONG (2u)
#define LINK_TYPE_UPDATE_REQ (3u)
#define LINK_TYPE_UPDATE_ACK (4u)
#define LINK_TYPE_VALVES     (0x20u)
#define LINK_TYPE_RESET      (0x22u)
#define LINK_TYPE_BUZZER     (0x24u)
#define LINK_TYPE_COMP_CFG   (0x26u)
#define LINK_TYPE_PASM       (0x28u)
#define LINK_TYPE_SIM        (0x2Au)
#define LINK_TYPE_CALIB_SET  (0x2Cu)
#define LINK_TYPE_PRESS_SET  (0x2Eu)
#define LINK_TYPE_PROF_SET   (0x30u)
#define LINK_TYPE_FACTORY    (0x32u)
#define LINK_TYPE_PROF_ACTIVE (0x34u)
#define LINK_TYPE_CTRL_SET   (0x36u)
#define LINK_TYPE_SVC_SET    (0x38u)
#define LINK_TYPE_VAG_SET    (0x3Au)
#define LINK_TYPE_PASM_PROF  (0x3Cu)
#define LINK_TYPE_JOURNAL_GET (0x3Eu)
#define LINK_TYPE_JOURNAL_CLR (0x40u)
#define LINK_TYPE_CAN_CMD    (0x42u)
#define LINK_TYPE_CAN_CAND   (0x44u)
#define LINK_TYPE_CAN_ACK    (0x46u)
#define LINK_TYPE_COMP_FAULT_CLR (0x48u)
#define LINK_TYPE_VALVE_TEST (0x4Au)
#define LINK_TYPE_MPU_CALIB  (0x4Cu)
#define LINK_TYPE_PWM_CFG    (0x4Eu)
#define LINK_TYPE_BUTTONS    (0x21u)
#define UPDATE_MAGIC         (0xB00710ADu)

#define REG32(addr) (*(volatile uint32_t *)(addr))
#define RCC_APB1ENR1_LK REG32(0x40021058u)
#define RCC_BDCR_LK     REG32(0x40021090u)
#define RTC_BKP0R_LK    REG32(0x58004050u)

enum { ST_HEAD = 0, ST_SEQ, ST_TYPE, ST_LEN, ST_PAYLOAD, ST_CRC };

static uint8_t s_state;
static uint8_t s_seq;
static uint8_t s_type;
static uint8_t s_len;
static uint8_t s_crc;
static uint8_t s_rxed;
static uint8_t s_payload_buf[240];
static uint8_t s_remote_btn_a;
static uint8_t s_remote_btn_b;
static uint32_t s_remote_btn_until;
static uint32_t s_last_byte_ms;
static volatile uint32_t s_ms;
static uint32_t s_last_ping_ms;
static uint32_t s_err_until_ms;
static uint8_t s_started;
static uint8_t s_led3 = 0xFFu; /* sentinel: force initial update (LED4 on until healthy) */
/* Error bits are defined in link.h (shared with error sources in modules). */
static uint32_t s_error_mask;

void link_error_raise(uint32_t bit)
{
    s_error_mask |= bit;
    s_err_until_ms = s_ms + 5000u;
}

uint32_t link_error_mask(void)
{
    return s_error_mask;
}

void SysTick_Handler(void)
{
    s_ms++;
}

static void led3_update(void)
{
    if (s_error_mask != 0u && (int32_t)(s_ms - s_err_until_ms) >= 0) {
        s_error_mask = 0;
    }
    uint8_t healthy = (s_started != 0u &&
                       (uint32_t)(s_ms - s_last_ping_ms) < 2000u &&
                       s_error_mask == 0u) ? 1u : 0u;
    if (healthy != s_led3) {
        s_led3 = healthy;
        led_ready_set(healthy);       /* LED3: solid = healthy */
        led_error_set(healthy ? 0u : 1u); /* LED4: solid = error present */
    }
}

static uint8_t crc8_add(uint8_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

extern uint8_t g_btn_a;
extern uint16_t g_vcar_mv;
extern uint16_t g_adc[13];
extern uint8_t g_btn_b;

static void send_frame_pl(uint8_t seq, uint8_t type, const uint8_t *pl, uint8_t len)
{
    uint8_t crc = 0;
    crc = crc8_add(crc, seq);
    crc = crc8_add(crc, type);
    crc = crc8_add(crc, len);
    uart3_send(LINK_HEAD);
    uart3_send(seq);
    uart3_send(type);
    uart3_send(len);
    for (uint8_t i = 0; i < len; i++) {
        uart3_send(pl[i]);
        crc = crc8_add(crc, pl[i]);
    }
    uart3_send(crc);
}

static void send_frame(uint8_t seq, uint8_t type)
{
    uint8_t crc = 0;
    crc = crc8_add(crc, seq);
    crc = crc8_add(crc, type);
    crc = crc8_add(crc, 0u);
    uart3_send(LINK_HEAD);
    uart3_send(seq);
    uart3_send(type);
    uart3_send(0u);
    uart3_send(crc);
}

void link_init(void)
{
    SYST_LOAD = 16000u - 1u;
    SYST_VAL = 0;
    SYST_CTRL = 7u; /* ENABLE | TICKINT | CLKSOURCE */
    s_state = ST_HEAD;
    s_seq = 0;
    s_type = 0;
    s_len = 0;
    s_crc = 0;
    s_rxed = 0;
}

void link_poll(void)
{
    __asm volatile ("cpsie i" ::: "memory"); /* guard: PRIMASK must stay clear (SysTick) */
    if (uart3_err_take() != 0u && s_started != 0u) {
        link_error_raise(LINK_ERR_RX_FRAME);
    }
    led3_update();
    if (s_state != ST_HEAD && (uint32_t)(s_ms - s_last_byte_ms) > 50u) {
        s_state = ST_HEAD; /* mid-frame gap: resync (desync trap on periodic streams) */
    }
    uint8_t b;
    if (uart3_rx_byte(&b) == 0u) {
        return;
    }
    s_last_byte_ms = s_ms;
    switch (s_state) {
    case ST_HEAD:
        if (b == LINK_HEAD) {
            s_state = ST_SEQ;
            s_crc = 0;
        }
        break;
    case ST_SEQ:
        s_seq = b;
        s_crc = crc8_add(s_crc, b);
        s_state = ST_TYPE;
        break;
    case ST_TYPE:
        s_type = b;
        s_crc = crc8_add(s_crc, b);
        s_state = ST_LEN;
        break;
    case ST_LEN:
        s_len = b;
        s_crc = crc8_add(s_crc, b);
        s_rxed = 0;
        if (b > 240u) {
            s_state = ST_HEAD;
        } else {
            s_state = (b == 0u) ? ST_CRC : ST_PAYLOAD;
        }
        break;
    case ST_PAYLOAD:
        if (s_rxed < sizeof(s_payload_buf)) {
            s_payload_buf[s_rxed] = b;
        }
        s_crc = crc8_add(s_crc, b);
        if (++s_rxed >= s_len) {
            s_state = ST_CRC;
        }
        break;
    default:
        if (b == s_crc && s_type == LINK_TYPE_UPDATE_REQ && s_len == 0u) {
            *(volatile uint32_t *)0x20007000u = UPDATE_MAGIC; /* SRAM survives warm reset */
            send_frame(s_seq, LINK_TYPE_UPDATE_ACK);
            delay_ms(50);
            *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u; /* NVIC_SystemReset */
        } else if (b == s_crc && s_type == LINK_TYPE_BUZZER && (s_len == 1u || s_len == 3u)) {
            if (s_len == 3u) {
                uint16_t fr = (uint16_t)s_payload_buf[1] | ((uint16_t)s_payload_buf[2] << 8);
                buzzer_set_tone(s_payload_buf[0], fr);
            } else {
                buzzer_set(s_payload_buf[0]);
            }
        } else if (b == s_crc && s_type == LINK_TYPE_COMP_CFG && s_len == 4u) {
            int16_t stop_x10 = (int16_t)((uint16_t)s_payload_buf[0] | ((uint16_t)s_payload_buf[1] << 8));
            int16_t restart_x10 = (int16_t)((uint16_t)s_payload_buf[2] | ((uint16_t)s_payload_buf[3] << 8));
            if (stop_x10 >= 600 && stop_x10 <= 1500 && restart_x10 >= 0 &&
                restart_x10 <= stop_x10 - 50) {
                if (settings_set_comp_temp(stop_x10, restart_x10)) {
                    compressor_set_thresholds(stop_x10, restart_x10);
                }
            }
        } else if (b == s_crc && s_type == LINK_TYPE_RESET && s_len == 0u) {
            send_frame(s_seq, 0x23u);
            delay_ms(50);
            *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u; /* NVIC_SystemReset */
        } else if (b == s_crc && s_type == LINK_TYPE_BUTTONS && s_len == 2u) {
            s_remote_btn_a = s_payload_buf[0];
            s_remote_btn_b = s_payload_buf[1];
            s_remote_btn_until = s_ms + 1000u;
        } else if (b == s_crc && s_type == LINK_TYPE_SIM && s_len == 1u) {
            settings_set_sim_flags(s_payload_buf[0]); /* bit0 plant, bit1 lift */
        } else if (b == s_crc && s_type == LINK_TYPE_SVC_SET && s_len == 2u) {
            settings_set_service_offset((int16_t)((uint16_t)s_payload_buf[0] | ((uint16_t)s_payload_buf[1] << 8)));
        } else if (b == s_crc && s_type == LINK_TYPE_VAG_SET && s_len == 1u) {
            settings_set_vag_mode(s_payload_buf[0]);
        } else if (b == s_crc && s_type == LINK_TYPE_PASM_PROF && s_len == 3u) {
            if (control_calibration_allowed()) {
                settings_set_profile_pasm_duty(s_payload_buf[0], s_payload_buf[1], s_payload_buf[2]);
            }
        } else if (b == s_crc && s_type == LINK_TYPE_CALIB_SET && s_len == 6u) {
            if (control_calibration_allowed()) { /* SERVICE or sim bench only */
                settings_calib_set_point(s_payload_buf[0], s_payload_buf[1],
                    (uint16_t)(s_payload_buf[2] | ((uint16_t)s_payload_buf[3] << 8)),
                    (int16_t)((uint16_t)s_payload_buf[4] | ((uint16_t)s_payload_buf[5] << 8)));
            }
        } else if (b == s_crc && s_type == LINK_TYPE_PRESS_SET && s_len == 5u) {
            if (control_calibration_allowed()) {
                settings_set_press(s_payload_buf[0],
                    (uint16_t)(s_payload_buf[1] | ((uint16_t)s_payload_buf[2] << 8)),
                    (uint16_t)(s_payload_buf[3] | ((uint16_t)s_payload_buf[4] << 8)));
            }
        } else if (b == s_crc && s_type == LINK_TYPE_PROF_ACTIVE && s_len == 1u) {
            settings_set_active_profile(s_payload_buf[0]);
        } else if (b == s_crc && s_type == LINK_TYPE_CTRL_SET && s_len == 2u) {
            settings_set_ctrl_params(s_payload_buf[0], s_payload_buf[1]);
        } else if (b == s_crc && s_type == LINK_TYPE_FACTORY && s_len == 0u) {
            settings_factory_reset();
            compressor_set_thresholds(1000, 800);
        } else if (b == s_crc && s_type == LINK_TYPE_PROF_SET && s_len == 4u) {
            if (control_calibration_allowed()) {
                settings_set_profile_height_mm(s_payload_buf[0], s_payload_buf[1],
                    (int16_t)((uint16_t)s_payload_buf[2] | ((uint16_t)s_payload_buf[3] << 8)));
            }
        } else if (b == s_crc && s_type == LINK_TYPE_JOURNAL_GET && (s_len == 1u || s_len == 2u)) {
            uint8_t max = s_payload_buf[0];
            uint8_t offset = (s_len == 2u) ? s_payload_buf[1] : 0u;
            if (max > 7) max = 7; /* 1 + 7*32 fits link payload (240 B) and LEN (uint8) */
            journal_entry_t entries[7];
            uint8_t n = journal_get_entries(entries, max, offset);
            uint8_t pl[1 + n * sizeof(journal_entry_t)];
            pl[0] = n;
            for (uint8_t i = 0; i < n; i++) {
                uint8_t *e = (uint8_t *)&entries[i];
                for (int b2 = 0; b2 < (int)sizeof(journal_entry_t); b2++) {
                    pl[1 + i * sizeof(journal_entry_t) + b2] = e[b2];
                }
            }
            send_frame_pl(s_seq, LINK_TYPE_JOURNAL_GET, pl, 1 + n * sizeof(journal_entry_t));
        } else if (b == s_crc && s_type == LINK_TYPE_JOURNAL_CLR && s_len == 0u) {
            if (service_active()) { /* SERVICE only */
                journal_clear();
            }
        } else if (b == s_crc && s_type == LINK_TYPE_CAN_CMD && s_len >= 1u) {
            uint8_t cmd = s_payload_buf[0];
            if (cmd == 1u) {
                fdcan_obd_start();
            } else if (cmd == 2u) {
                fdcan_obd_stop();
            } else if (cmd == 3u) {
                fdcan_learn_start();
            } else if (cmd == 4u) {
                fdcan_learn_stop();
            } else if (cmd == 5u && s_len >= 2u) {
                fdcan_learn_action(s_payload_buf[1]);
            } else if (cmd == 6u && s_len >= 3u) {
                uint8_t off = s_payload_buf[1];
                uint8_t max = s_payload_buf[2];
                if (max > 8u) max = 8u; /* 2 + 8*26 = 210 B fits link payload */
                fdcan_candidate_t cands[8];
                uint8_t n = fdcan_learn_get_candidates_offset(cands, max, off);
                uint8_t pl[2 + 8 * 26];
                pl[0] = fdcan_learn_candidates_count();
                pl[1] = n;
                uint8_t *q = &pl[2];
                for (uint8_t i = 0; i < n; i++) {
                    uint32_t id = cands[i].id;
                    uint32_t ts = cands[i].timestamp;
                    q[0] = (uint8_t)id; q[1] = (uint8_t)(id >> 8);
                    q[2] = (uint8_t)(id >> 16); q[3] = (uint8_t)(id >> 24);
                    q[4] = cands[i].ide;
                    q[5] = cands[i].dlc;
                    for (int k = 0; k < 8; k++) q[6 + k] = cands[i].data[k];
                    for (int k = 0; k < 8; k++) q[14 + k] = cands[i].changed[k];
                    q[22] = (uint8_t)ts; q[23] = (uint8_t)(ts >> 8);
                    q[24] = (uint8_t)(ts >> 16); q[25] = (uint8_t)(ts >> 24);
                    q += 26;
                }
                send_frame_pl(s_seq, LINK_TYPE_CAN_CAND, pl, (uint8_t)(2u + (uint32_t)n * 26u));
            } else if (cmd == 7u && s_len >= 7u) {
                uint16_t scale = (uint16_t)((uint16_t)s_payload_buf[5] | ((uint16_t)s_payload_buf[6] << 8));
                bool ok = fdcan_bind_candidate(s_payload_buf[1], (fdcan_bind_fn_t)s_payload_buf[2],
                                               s_payload_buf[3], s_payload_buf[4], scale);
                uint8_t ack[2] = { 7u, ok ? 1u : 0u };
                send_frame_pl(s_seq, LINK_TYPE_CAN_ACK, ack, 2u);
            } else if (cmd == 8u && s_len >= 3u) {
                fdcan_obd_set_period((uint16_t)((uint16_t)s_payload_buf[1] | ((uint16_t)s_payload_buf[2] << 8)));
            }
        } else if (b == s_crc && s_type == LINK_TYPE_COMP_FAULT_CLR && s_len == 0u) {
            compressor_fault_clear();
        } else if (b == s_crc && s_type == LINK_TYPE_PASM && s_len == 2u) {
            pasm_set_duty(s_payload_buf[0], s_payload_buf[1]);
        } else if (b == s_crc && s_type == LINK_TYPE_VALVES && s_len == 2u) {
            /* payload captured in s_payload_buf via ST_PAYLOAD accumulation below */
            valves_remote_set(s_payload_buf[0], s_payload_buf[1]);
        } else if (b == s_crc && s_type == LINK_TYPE_VALVE_TEST && s_len == 2u) {
            valves_test_set(s_payload_buf[0], s_payload_buf[1]);
        } else if (b == s_crc && s_type == LINK_TYPE_MPU_CALIB && s_len == 0u) {
            mpu6050_calib_restart();
        } else if (b == s_crc && s_type == LINK_TYPE_PWM_CFG && s_len == 3u) {
            uint16_t f = (uint16_t)(s_payload_buf[0] | ((uint16_t)s_payload_buf[1] << 8));
            valves_pwm_config(f, s_payload_buf[2]);
        } else if (b == s_crc && s_type == LINK_TYPE_PING && s_len == 0u) {
            if (s_started == 0u) {
                s_started = 1u;
                s_err_until_ms = 0;
            }
            s_last_ping_ms = s_ms;
            {
                uint8_t pl[200];
                pl[0] = g_btn_a;
                pl[1] = g_btn_b;
                pl[2] = valves_eff_a();
                pl[3] = valves_eff_b();
                pl[4] = (uint8_t)g_vcar_mv;
                pl[5] = (uint8_t)(g_vcar_mv >> 8);
                for (int i = 0; i < 13; i++) {
                    pl[6 + 2 * i] = (uint8_t)g_adc[i];
                    pl[7 + 2 * i] = (uint8_t)(g_adc[i] >> 8);
                }
                /* F1 extension: compressor supervisor state + live error mask. */
                int16_t tx10 = compressor_temp_x10();
                pl[32] = compressor_state();
                pl[33] = (uint8_t)tx10;
                pl[34] = (uint8_t)(tx10 >> 8);
                pl[35] = compressor_attempts();
                pl[36] = (uint8_t)s_error_mask;
                int16_t tstop = compressor_temp_stop_x10();
                int16_t trestart = compressor_temp_restart_x10();
                pl[37] = (uint8_t)tstop;
                pl[38] = (uint8_t)(tstop >> 8);
                pl[39] = (uint8_t)trestart;
                pl[40] = (uint8_t)(trestart >> 8);
                pl[41] = buzzer_is_on();
                /* F2 extension @42: calibration snapshot for the web wizard. */
                {
                    const settings_t *st = settings_get();
                    uint8_t p = 42u;
                    pl[p++] = st->calibrated ? 1u : 0u;
                    pl[p++] = (uint8_t)st->active_profile;
                    pl[p++] = (uint8_t)st->calib_valid;
                    pl[p++] = (uint8_t)(st->calib_valid >> 8);
                    for (int i = 0; i < 4; i++) { pl[p++] = (uint8_t)st->height_min[i]; pl[p++] = (uint8_t)(st->height_min[i] >> 8); }
                    for (int i = 0; i < 4; i++) { pl[p++] = (uint8_t)st->height_norm[i]; pl[p++] = (uint8_t)(st->height_norm[i] >> 8); }
                    for (int i = 0; i < 4; i++) { pl[p++] = (uint8_t)st->height_max[i]; pl[p++] = (uint8_t)(st->height_max[i] >> 8); }
                    for (int i = 0; i < 4; i++) { uint16_t v = (uint16_t)st->calib_mm_min[i]; pl[p++] = (uint8_t)v; pl[p++] = (uint8_t)(v >> 8); }
                    for (int i = 0; i < 4; i++) { uint16_t v = (uint16_t)st->calib_mm_norm[i]; pl[p++] = (uint8_t)v; pl[p++] = (uint8_t)(v >> 8); }
                    for (int i = 0; i < 4; i++) { uint16_t v = (uint16_t)st->calib_mm_max[i]; pl[p++] = (uint8_t)v; pl[p++] = (uint8_t)(v >> 8); }
                    for (int pf = 0; pf < 4; pf++) {
                        for (int i = 0; i < 4; i++) { uint16_t v = (uint16_t)st->prof_height_mm[pf][i]; pl[p++] = (uint8_t)v; pl[p++] = (uint8_t)(v >> 8); }
                    }
                    for (int i = 0; i < 4; i++) { pl[p++] = (uint8_t)st->press_zero[i]; pl[p++] = (uint8_t)(st->press_zero[i] >> 8); }
                    for (int i = 0; i < 4; i++) { pl[p++] = (uint8_t)st->press_scale[i]; pl[p++] = (uint8_t)(st->press_scale[i] >> 8); }
                    pl[p++] = (uint8_t)st->press_zero_rx;
                    pl[p++] = (uint8_t)(st->press_zero_rx >> 8);
                    pl[p++] = (uint8_t)st->press_scale_rx;
                    pl[p++] = (uint8_t)(st->press_scale_rx >> 8);
                    pl[p++] = (uint8_t)st->ctrl_flags;
                    pl[p++] = (uint8_t)st->ctrl_deadband_mm;
                    pl[p++] = (uint8_t)(st->ctrl_deadband_mm >> 8);
                    pl[p++] = (uint8_t)st->ctrl_ramp_mm_s;
                    pl[p++] = (uint8_t)(st->ctrl_ramp_mm_s >> 8);
                    pl[p++] = service_active() ? 1u : 0u; /* @151 SERVICE mode */
                    pl[p++] = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u; /* @152 VAG mode */
                    /* F5 extension @153: CAN status */
                    pl[p++] = (uint8_t)fdcan_source(); /* @153 source */
                    pl[p++] = fdcan_bus_ok() ? 1u : 0u; /* @154 bus ok */
                    {
                        uint16_t spd = fdcan_speed_kmh();
                        uint16_t rpm = fdcan_rpm();
                        uint32_t rx = fdcan_rx_count();
                        uint32_t tx = fdcan_tx_count();
                        uint32_t err = fdcan_err_count();
                        pl[p++] = (uint8_t)spd; pl[p++] = (uint8_t)(spd >> 8); /* @155 */
                        pl[p++] = (uint8_t)rpm; pl[p++] = (uint8_t)(rpm >> 8); /* @157 */
                        for (int k = 0; k < 4; k++) pl[p++] = (uint8_t)(rx >> (8 * k)); /* @159 */
                        for (int k = 0; k < 4; k++) pl[p++] = (uint8_t)(tx >> (8 * k)); /* @163 */
                        for (int k = 0; k < 4; k++) pl[p++] = (uint8_t)(err >> (8 * k)); /* @167 */
                    }
                    pl[p++] = fdcan_learn_active() ? 1u : 0u; /* @171 */
                    pl[p++] = fdcan_learn_candidates_count(); /* @172 */
                    {
                        uint32_t em = s_error_mask; /* @173 full 32-bit error mask */
                        for (int k = 0; k < 4; k++) pl[p++] = (uint8_t)(em >> (8 * k));
                    }
                    {
                        uint16_t ic = valves_avg_current_ma(); /* @177 I_VALVES avg mA */
                        pl[p++] = (uint8_t)ic; pl[p++] = (uint8_t)(ic >> 8);
                    }
                    {
                        mpu6050_result_t m; /* @179 MPU-6050: roll/pitch/|a|/flags */
                        mpu6050_get(&m);
                        pl[p++] = (uint8_t)m.roll_x10; pl[p++] = (uint8_t)(m.roll_x10 >> 8);
                        pl[p++] = (uint8_t)m.pitch_x10; pl[p++] = (uint8_t)(m.pitch_x10 >> 8);
                        pl[p++] = (uint8_t)m.acc_mg; pl[p++] = (uint8_t)(m.acc_mg >> 8);
                        pl[p++] = (uint8_t)((m.online ? 1u : 0u) | (m.valid ? 2u : 0u));
                        pl[p++] = (uint8_t)m.irq_count; pl[p++] = (uint8_t)(m.irq_count >> 8);
                    }
                    send_frame_pl(s_seq, LINK_TYPE_PONG, pl, p);
                }
            }
            led_toggle();
            led3_update();
        }
        s_state = (b == LINK_HEAD) ? ST_SEQ : ST_HEAD;
        if (s_state == ST_SEQ) {
            s_crc = 0;
        }
        break;
    }
}

uint32_t link_uptime_ms(void)
{
    return s_ms;
}

uint8_t link_remote_gpa(void)
{
    if ((int32_t)(s_ms - s_remote_btn_until) >= 0) {
        return 0;
    }
    return s_remote_btn_a;
}

uint8_t link_remote_gpb(void)
{
    if ((int32_t)(s_ms - s_remote_btn_until) >= 0) {
        return 0;
    }
    return s_remote_btn_b;
}
