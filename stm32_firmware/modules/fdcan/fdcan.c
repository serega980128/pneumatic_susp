#include "fdcan.h"
#include "settings.h"
#include "link.h"
#include <string.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* STM32G431 FDCAN1 (RM0440 / CMSIS stm32g431xx.h):
 * global regs at 0x40006400, config regs (CKDIV) at 0x40006500,
 * shared message RAM at 0x4000A400 with a fixed layout (no SIDFC/XIDFC/RXF0C):
 *   0x000 28 x 4B std filters | 0x070 8 x 8B ext filters
 *   0x0B0 3 x 72B Rx FIFO 0   | 0x188 3 x 72B Rx FIFO 1
 *   0x260 3 x 8B Tx event FIFO | 0x278 3 x 72B Tx FIFO/queue */
#define FDCAN1_BASE        (0x40006400u)
#define FDCAN_CONFIG_BASE  (0x40006500u)
#define SRAMCAN_BASE       (0x4000A400u)

#define FDCAN_DBTP         REG32(FDCAN1_BASE + 0x00Cu)
#define FDCAN_TEST         REG32(FDCAN1_BASE + 0x010u)
#define FDCAN_CCCR         REG32(FDCAN1_BASE + 0x018u)
#define FDCAN_NBTP         REG32(FDCAN1_BASE + 0x01Cu)
#define FDCAN_ECR          REG32(FDCAN1_BASE + 0x040u)
#define FDCAN_PSR          REG32(FDCAN1_BASE + 0x044u)
#define FDCAN_IR           REG32(FDCAN1_BASE + 0x050u)
#define FDCAN_IE           REG32(FDCAN1_BASE + 0x054u)
#define FDCAN_ILS          REG32(FDCAN1_BASE + 0x058u)
#define FDCAN_ILE          REG32(FDCAN1_BASE + 0x05Cu)
#define FDCAN_RXGFC        REG32(FDCAN1_BASE + 0x080u)
#define FDCAN_XIDAM        REG32(FDCAN1_BASE + 0x084u)
#define FDCAN_RXF0S        REG32(FDCAN1_BASE + 0x090u)
#define FDCAN_RXF0A        REG32(FDCAN1_BASE + 0x094u)
#define FDCAN_TXBC         REG32(FDCAN1_BASE + 0x0C0u)
#define FDCAN_TXFQS        REG32(FDCAN1_BASE + 0x0C4u)
#define FDCAN_TXBAR        REG32(FDCAN1_BASE + 0x0CCu)
#define FDCAN_CKDIV        REG32(FDCAN_CONFIG_BASE + 0x000u)

/* CCCR bits */
#define CCCR_INIT          (1u << 0)
#define CCCR_CCE           (1u << 1)
#define CCCR_ASM           (1u << 2)
#define CCCR_CSA           (1u << 3)
#define CCCR_CSR           (1u << 4)
#define CCCR_MON           (1u << 5)
#define CCCR_DAR           (1u << 6)
#define CCCR_TEST          (1u << 7)
#define CCCR_FDOE          (1u << 8)
#define CCCR_BRSE          (1u << 9)
#define CCCR_TXP           (1u << 14)

/* PSR bits */
#define PSR_EP             (1u << 5)
#define PSR_BO             (1u << 7)

/* Message RAM offsets */
#define MSGRAM_FLSSA       (0x000u)
#define MSGRAM_RF0SA       (0x0B0u)
#define MSGRAM_TFQSA       (0x278u)
#define MSGRAM_SIZE        (0x350u)
#define ELEM_SIZE          (72u)

/* Clock: HSI16 -> PCLK1 = 16 MHz, FDCAN kernel clock = PCLK1, CKDIV = /1.
 * Nominal 500 kbps: prescaler 2 (NBRP=1), TSEG1=13, TSEG2=2, SJW=2
 * -> 16 MHz / 2 / (1 + 13 + 2) = 500 kbps, sample point 87.5 %. */
#define NBTP_500K          ((1u << 25) | (1u << 16) | (12u << 8) | 1u)
/* Data phase (unused in classic mode, set for later FD): 2 Mbit/s */
#define DBTP_2M            ((3u << 8) | (0u << 4) | 0u)

#define WAIT_LOOPS         (100000u)

/* OBD-II standard IDs */
#define OBD_REQ_ID         (0x7DFu)   /* Functional broadcast request */
#define OBD_RESP_ID_BASE   (0x7E8u)   /* ECU response base (0x7E8-0x7EF) */
#define OBD_MODE_01        (0x01u)
#define OBD_PID_SPEED      (0x0Du)    /* Vehicle speed km/h */
#define OBD_PID_RPM        (0x0Cu)    /* Engine RPM */
#define OBD_POLL_MS        (200u)
#define OBD_PERIOD_MIN_MS  (100u)
#define OBD_PERIOD_MAX_MS  (5000u)

/* Learn mode */
#define LEARN_MAX_CAND     (32u)
#define LEARN_ACTION_MS    (2000u)

/* Internal state */
static fdcan_source_t s_src = FDCAN_SRC_NONE;
static uint16_t s_speed_kmh = 0;
static uint16_t s_rpm = 0;
static uint32_t s_last_obd_poll = 0;
static uint8_t s_obd_pid = OBD_PID_SPEED;
static uint16_t s_obd_period_ms = OBD_POLL_MS;
static bool s_initialized = false;
static bool s_bus_ok = false;
static bool s_prev_bo = false;
static bool s_prev_ep = false;

/* Learn state */
static bool s_learn_active = false;
static uint8_t s_learn_action = 0;
static uint32_t s_learn_action_time = 0;
static fdcan_candidate_t s_candidates[LEARN_MAX_CAND];
static uint8_t s_cand_count = 0;
static fdcan_candidate_t s_pre_action_snapshot[LEARN_MAX_CAND];
static uint8_t s_snap_count = 0;

/* Bound frames for direct CAN */
typedef struct {
    bool valid;
    uint32_t id;
    uint8_t ide;
    uint8_t byte_idx;
    uint8_t bit_mask;
    uint16_t scale;
    uint16_t offset;
} fdcan_bind_t;

static fdcan_bind_t s_binds[5];

/* Counters */
static uint32_t s_rx_cnt = 0;
static uint32_t s_tx_cnt = 0;
static uint32_t s_err_cnt = 0;

static void fdcan_learn_capture(uint32_t id, bool xtd, uint8_t dlc, const uint8_t *data);

static bool fdcan_send_std(uint32_t id, uint8_t dlc, const uint8_t *d)
{
    if (!s_initialized) return false;
    uint32_t fqs = FDCAN_TXFQS;
    if ((fqs & (1u << 21)) != 0u) return false;  /* Tx FIFO/queue full */
    uint32_t idx = (fqs >> 16) & 0x3u;
    if (idx >= 3u) return false;
    if (dlc > 8u) dlc = 8u;

    uint8_t p[8] = {0};
    if (d != NULL) memcpy(p, d, dlc);
    volatile uint32_t *t = (volatile uint32_t *)(SRAMCAN_BASE + MSGRAM_TFQSA + idx * ELEM_SIZE);
    t[0] = (id & 0x7FFu) << 18;            /* standard ID, data frame, ESI=0 */
    t[1] = ((uint32_t)dlc << 16);          /* DLC, classic CAN */
    t[2] = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    t[3] = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
    FDCAN_TXBAR = (1u << idx);
    s_tx_cnt++;
    return true;
}

static void fdcan_send_obd_request(uint8_t pid)
{
    uint8_t d[8] = {0x02u, OBD_MODE_01, pid, 0u, 0u, 0u, 0u, 0u};
    (void)fdcan_send_std(OBD_REQ_ID, 8u, d);
}

static void fdcan_process_rx(void)
{
    /* Rx FIFO0 holds at most 3 elements: bounded drain */
    for (uint8_t guard = 0; guard < 3u; guard++) {
        uint32_t st = FDCAN_RXF0S;
        if ((st & 0xFu) == 0u) break;
        uint32_t gi = (st >> 8) & 0x3u;
        if (gi >= 3u) gi = 0u;
        volatile uint32_t *e = (volatile uint32_t *)(SRAMCAN_BASE + MSGRAM_RF0SA + gi * ELEM_SIZE);

        uint32_t w0 = e[0];
        uint32_t w1 = e[1];
        bool xtd = (w0 & (1u << 30)) != 0u;
        bool rtr = (w0 & (1u << 29)) != 0u;
        uint32_t id = xtd ? (w0 & 0x1FFFFFFFu) : ((w0 >> 18) & 0x7FFu);
        uint8_t dlc = (uint8_t)((w1 >> 16) & 0xFu);
        if (dlc > 8u) dlc = 8u;

        uint8_t data[8] = {0};
        for (uint8_t i = 0; i < dlc; i++) {
            data[i] = (uint8_t)(e[2u + (i >> 2)] >> ((i & 3u) * 8u));
        }

        FDCAN_RXF0A = gi;  /* release element */
        s_rx_cnt++;
        if (rtr) continue;

        /* OBD-II response (ISO 15765-4 single frame, mode 01 positive response) */
        if (!xtd && id >= OBD_RESP_ID_BASE && id <= 0x7EFu) {
            if (dlc >= 5u && data[0] >= 3u && data[1] == 0x41u) {
                uint8_t resp_pid = data[2];
                if (resp_pid == OBD_PID_SPEED) {
                    s_speed_kmh = data[3];
                } else if (resp_pid == OBD_PID_RPM) {
                    s_rpm = (uint16_t)((((uint16_t)data[3] << 8) | data[4]) / 4u);
                }
            }
        }

        if (s_learn_active) {
            fdcan_learn_capture(id, xtd, dlc, data);
        }

        /* Bound frame handling (direct CAN) */
        for (int i = 0; i < 5; i++) {
            if (s_binds[i].valid && s_binds[i].id == id && s_binds[i].ide == (uint8_t)xtd) {
                if (s_binds[i].byte_idx < dlc) {
                    uint8_t val = data[s_binds[i].byte_idx] & s_binds[i].bit_mask;
                    if (i == FDCAN_BIND_SPEED) {
                        s_speed_kmh = (uint16_t)((val * s_binds[i].scale) + s_binds[i].offset);
                        s_src = FDCAN_SRC_DIRECT;
                    } else if (i == FDCAN_BIND_RPM) {
                        s_rpm = (uint16_t)((val * s_binds[i].scale) + s_binds[i].offset);
                    }
                }
                break;
            }
        }
    }
}

static void fdcan_learn_capture(uint32_t id, bool xtd, uint8_t dlc, const uint8_t *data)
{
    for (int i = 0; i < s_cand_count; i++) {
        if (s_candidates[i].id == id && s_candidates[i].ide == (uint8_t)xtd) {
            const uint8_t *snap = s_pre_action_snapshot[i].data;
            for (int b = 0; b < dlc && b < 8; b++) {
                if (data[b] != snap[b]) {
                    s_candidates[i].changed[b] = 1;
                }
            }
            memcpy(s_candidates[i].data, data, dlc);
            s_candidates[i].dlc = dlc;
            s_candidates[i].timestamp = link_uptime_ms();
            return;
        }
    }

    if (s_cand_count < LEARN_MAX_CAND) {
        fdcan_candidate_t *c = &s_candidates[s_cand_count];
        c->id = id;
        c->ide = (uint8_t)xtd;
        c->dlc = dlc;
        memcpy(c->data, data, dlc);
        memset(c->changed, 0, 8);
        c->timestamp = link_uptime_ms();
        s_cand_count++;
    }
}

void fdcan_init(void)
{
    s_rx_cnt = s_tx_cnt = s_err_cnt = 0;
    s_speed_kmh = 0;
    s_rpm = 0;
    s_src = FDCAN_SRC_NONE;
    s_learn_active = false;
    s_learn_action = 0;
    s_cand_count = 0;
    s_snap_count = 0;
    s_initialized = false;
    s_bus_ok = false;
    s_prev_bo = false;
    s_prev_ep = false;
    memset(s_binds, 0, sizeof(s_binds));

    /* Clocks: GPIOA, FDCAN1 (APB1), kernel clock source = PCLK1 (16 MHz HSI) */
    REG32(0x4002104Cu) |= (1u << 0);    /* RCC_AHB2ENR GPIOAEN */
    REG32(0x40021058u) |= (1u << 25);   /* RCC_APB1ENR1 FDCANEN */
    uint32_t ccipr = REG32(0x40021088u);
    REG32(0x40021088u) = (ccipr & ~(3u << 24)) | (2u << 24); /* FDCANSEL = PCLK1 */
    (void)REG32(0x40021088u);

    /* PA11 = FDCAN1_RX (AF9), PA12 = FDCAN1_TX (AF9) */
    uint32_t moder = REG32(0x48000000u);
    moder = (moder & ~((3u << 22) | (3u << 24))) | (2u << 22) | (2u << 24);
    REG32(0x48000000u) = moder;
    uint32_t afrh = REG32(0x48000024u);
    afrh = (afrh & ~((0xFu << 8) | (0xFu << 12))) | (9u << 8) | (9u << 12);
    REG32(0x48000024u) = afrh;
    (void)REG32(FDCAN1_BASE + 0x000u); /* CREL read: sync APB access */

    /* Exit sleep, enter init + config mode (bounded waits) */
    if (FDCAN_CCCR & CCCR_CSR) {
        FDCAN_CCCR &= ~CCCR_CSR;
        uint32_t t = WAIT_LOOPS;
        while ((FDCAN_CCCR & CCCR_CSA) != 0u && --t != 0u) { }
    }
    FDCAN_CCCR |= CCCR_INIT;
    uint32_t t = WAIT_LOOPS;
    while ((FDCAN_CCCR & CCCR_INIT) == 0u && --t != 0u) { }
    FDCAN_CCCR |= CCCR_CCE;

    FDCAN_CKDIV = 0u;  /* divide by 1 */
    FDCAN_TEST = 0u;
    FDCAN_CCCR = (FDCAN_CCCR & ~(CCCR_ASM | CCCR_MON | CCCR_DAR | CCCR_TEST |
                                 CCCR_TXP | CCCR_FDOE | CCCR_BRSE)) | CCCR_INIT | CCCR_CCE;
    FDCAN_NBTP = NBTP_500K;
    FDCAN_DBTP = DBTP_2M;
    FDCAN_TXBC = 0u;   /* Tx FIFO mode, 3 buffers */

    /* Flush fixed message RAM and install accept-all std filter -> Rx FIFO0 */
    volatile uint32_t *ram = (volatile uint32_t *)SRAMCAN_BASE;
    for (uint32_t i = 0; i < MSGRAM_SIZE / 4u; i++) ram[i] = 0u;
    ram[MSGRAM_FLSSA / 4u] = (2u << 30) | (1u << 27); /* SFT=mask, SFEC=FIFO0, ID1=0, ID2(mask)=0 */
    FDCAN_XIDAM = 0x1FFFFFFFu;
    FDCAN_RXGFC = (1u << 16); /* LSS=1, LSE=0; non-matching std/ext -> FIFO0 */

    FDCAN_IE = 0u;
    FDCAN_ILS = 0u;
    FDCAN_ILE = 0u;
    FDCAN_IR = 0x00FFFFFFu; /* clear all flags (W1C) */

    FDCAN_CCCR &= ~CCCR_INIT;
    t = WAIT_LOOPS;
    while ((FDCAN_CCCR & CCCR_INIT) != 0u && --t != 0u) { }
    s_initialized = ((FDCAN_CCCR & CCCR_INIT) == 0u);
}

void fdcan_poll(uint32_t now_ms)
{
    if (!s_initialized) return;

    fdcan_process_rx();

    uint32_t psr = FDCAN_PSR;
    bool bo = (psr & PSR_BO) != 0u;
    bool ep = (psr & PSR_EP) != 0u;
    if ((bo && !s_prev_bo) || (ep && !s_prev_ep)) s_err_cnt++;
    s_prev_bo = bo;
    s_prev_ep = ep;
    s_bus_ok = !bo && !ep;

    if (s_src == FDCAN_SRC_OBD && (uint32_t)(now_ms - s_last_obd_poll) >= s_obd_period_ms) {
        s_last_obd_poll = now_ms;
        fdcan_send_obd_request(s_obd_pid);
        s_obd_pid = (s_obd_pid == OBD_PID_SPEED) ? OBD_PID_RPM : OBD_PID_SPEED;
    }

    if (s_learn_active && s_learn_action != 0u &&
        (uint32_t)(now_ms - s_learn_action_time) >= LEARN_ACTION_MS) {
        s_learn_action = 0u;
    }
}

void fdcan_obd_start(void)
{
    s_src = FDCAN_SRC_OBD;
    s_obd_pid = OBD_PID_SPEED;
    s_last_obd_poll = 0;
}

void fdcan_obd_stop(void)
{
    if (s_src == FDCAN_SRC_OBD) {
        s_src = FDCAN_SRC_NONE;
    }
}

bool fdcan_obd_active(void)
{
    return s_src == FDCAN_SRC_OBD;
}

void fdcan_learn_start(void)
{
    s_learn_active = true;
    s_cand_count = 0;
    s_snap_count = 0;
    s_src = FDCAN_SRC_DIRECT;
}

void fdcan_learn_stop(void)
{
    s_learn_active = false;
    s_learn_action = 0;
    if (s_src == FDCAN_SRC_DIRECT && !s_binds[FDCAN_BIND_SPEED].valid) {
        s_src = FDCAN_SRC_NONE;
    }
}

bool fdcan_learn_active(void)
{
    return s_learn_active;
}

void fdcan_learn_action(uint8_t action_id)
{
    if (!s_learn_active) return;

    s_learn_action = action_id;
    s_learn_action_time = link_uptime_ms();

    s_snap_count = s_cand_count;
    for (int i = 0; i < s_cand_count; i++) {
        s_pre_action_snapshot[i] = s_candidates[i];
    }
}

void fdcan_obd_set_period(uint16_t ms)
{
    if (ms < OBD_PERIOD_MIN_MS) ms = OBD_PERIOD_MIN_MS;
    if (ms > OBD_PERIOD_MAX_MS) ms = OBD_PERIOD_MAX_MS;
    s_obd_period_ms = ms;
}

uint8_t fdcan_learn_candidates_count(void)
{
    return s_cand_count;
}

uint8_t fdcan_learn_get_candidates_offset(fdcan_candidate_t *out, uint8_t max, uint8_t offset)
{
    if (out == NULL || offset >= s_cand_count) return 0;
    uint8_t avail = (uint8_t)(s_cand_count - offset);
    uint8_t n = (avail < max) ? avail : max;
    for (uint8_t i = 0; i < n; i++) {
        out[i] = s_candidates[offset + i];
    }
    return n;
}

uint8_t fdcan_learn_get_candidates(fdcan_candidate_t *out, uint8_t max)
{
    return fdcan_learn_get_candidates_offset(out, max, 0);
}

bool fdcan_bind_candidate(uint8_t cand_idx, fdcan_bind_fn_t fn,
                          uint8_t byte_idx, uint8_t bit_mask, uint16_t scale)
{
    if (cand_idx >= s_cand_count || fn >= 5) return false;

    fdcan_candidate_t *c = &s_candidates[cand_idx];
    fdcan_bind_t *b = &s_binds[fn];

    b->valid = true;
    b->id = c->id;
    b->ide = c->ide;
    b->byte_idx = byte_idx;
    b->bit_mask = bit_mask;
    b->scale = scale;
    b->offset = 0;

    return true;
}

uint16_t fdcan_speed_kmh(void)
{
    return s_speed_kmh;
}

uint16_t fdcan_rpm(void)
{
    return s_rpm;
}

fdcan_source_t fdcan_source(void)
{
    return s_src;
}

bool fdcan_bus_ok(void)
{
    return s_initialized && s_bus_ok;
}

uint32_t fdcan_rx_count(void)
{
    return s_rx_cnt;
}

uint32_t fdcan_tx_count(void)
{
    return s_tx_cnt;
}

uint32_t fdcan_err_count(void)
{
    return s_err_cnt;
}

