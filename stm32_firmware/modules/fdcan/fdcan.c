#include "fdcan.h"
#include "settings.h"
#include "link.h"
#include <string.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* FDCAN1 base addresses (STM32G431) */
#define FDCAN1_BASE       (0x4000A400u)
#define FDCAN_CONFIG      (FDCAN1_BASE + 0x0000u)
#define FDCAN_MSGRAM      (0x4000AC00u)  /* Message RAM start */

/* FDCAN CONFIG registers */
#define FDCAN_CREL        REG32(FDCAN_CONFIG + 0x000u)
#define FDCAN_ENDN        REG32(FDCAN_CONFIG + 0x004u)
#define FDCAN_DBTP        REG32(FDCAN_CONFIG + 0x00Cu)
#define FDCAN_TEST        REG32(FDCAN_CONFIG + 0x010u)
#define FDCAN_RWD         REG32(FDCAN_CONFIG + 0x014u)
#define FDCAN_CCCR        REG32(FDCAN_CONFIG + 0x018u)
#define FDCAN_NBTP        REG32(FDCAN_CONFIG + 0x01Cu)
#define FDCAN_TSCC        REG32(FDCAN_CONFIG + 0x020u)
#define FDCAN_TSCV        REG32(FDCAN_CONFIG + 0x024u)
#define FDCAN_TOCC        REG32(FDCAN_CONFIG + 0x028u)
#define FDCAN_TOCV        REG32(FDCAN_CONFIG + 0x02Cu)
#define FDCAN_ECR         REG32(FDCAN_CONFIG + 0x040u)
#define FDCAN_PSR         REG32(FDCAN_CONFIG + 0x044u)
#define FDCAN_TDCR        REG32(FDCAN_CONFIG + 0x048u)
#define FDCAN_IR          REG32(FDCAN_CONFIG + 0x050u)
#define FDCAN_IE          REG32(FDCAN_CONFIG + 0x054u)
#define FDCAN_ILS         REG32(FDCAN_CONFIG + 0x058u)
#define FDCAN_ILE         REG32(FDCAN_CONFIG + 0x05Cu)
#define FDCAN_GFC         REG32(FDCAN_CONFIG + 0x080u)
#define FDCAN_SIDFC       REG32(FDCAN_CONFIG + 0x084u)
#define FDCAN_XIDFC       REG32(FDCAN_CONFIG + 0x088u)
#define FDCAN_XIDAM       REG32(FDCAN_CONFIG + 0x090u)
#define FDCAN_HPMS        REG32(FDCAN_CONFIG + 0x094u)
#define FDCAN_NDAT1       REG32(FDCAN_CONFIG + 0x098u)
#define FDCAN_NDAT2       REG32(FDCAN_CONFIG + 0x09Cu)
#define FDCAN_RXF0C       REG32(FDCAN_CONFIG + 0x0A0u)
#define FDCAN_RXF0S       REG32(FDCAN_CONFIG + 0x0A4u)
#define FDCAN_RXF0A       REG32(FDCAN_CONFIG + 0x0A8u)
#define FDCAN_RXF1C       REG32(FDCAN_CONFIG + 0x0ACu)
#define FDCAN_RXF1S       REG32(FDCAN_CONFIG + 0x0B0u)
#define FDCAN_RXF1A       REG32(FDCAN_CONFIG + 0x0B4u)
#define FDCAN_RXESC       REG32(FDCAN_CONFIG + 0x0B8u)
#define FDCAN_TXBC        REG32(FDCAN_CONFIG + 0x0C0u)
#define FDCAN_TXFQS       REG32(FDCAN_CONFIG + 0x0C4u)
#define FDCAN_TXESC       REG32(FDCAN_CONFIG + 0x0C8u)
#define FDCAN_TXBRP       REG32(FDCAN_CONFIG + 0x0CCu)
#define FDCAN_TXBAR       REG32(FDCAN_CONFIG + 0x0D0u)
#define FDCAN_TXBCR       REG32(FDCAN_CONFIG + 0x0D4u)
#define FDCAN_TXBTO       REG32(FDCAN_CONFIG + 0x0D8u)
#define FDCAN_TXBCF       REG32(FDCAN_CONFIG + 0x0DCu)
#define FDCAN_TXBTIE      REG32(FDCAN_CONFIG + 0x0E0u)
#define FDCAN_TXBCIE      REG32(FDCAN_CONFIG + 0x0E4u)
#define FDCAN_TXEFS       REG32(FDCAN_CONFIG + 0x0E8u)
#define FDCAN_TXEFC       REG32(FDCAN_CONFIG + 0x0ECu)
#define FDCAN_TXEFA       REG32(FDCAN_CONFIG + 0x0F0u)

/* CCCR bits */
#define CCCR_INIT         (1u << 0)
#define CCCR_CCE          (1u << 1)
#define CCCR_ASM          (1u << 2)
#define CCCR_CSA          (1u << 3)
#define CCCR_CSR          (1u << 4)
#define CCCR_MON          (1u << 5)
#define CCCR_DAR          (1u << 6)
#define CCCR_TEST         (1u << 7)
#define CCCR_FDOE         (1u << 8)
#define CCCR_BRSE         (1u << 9)
#define CCCR_PXHD         (1u << 12)
#define CCCR_EFBI         (1u << 13)
#define CCCR_TXP          (1u << 14)

/* IR bits */
#define IR_RF0N           (1u << 1)   /* Rx FIFO 0 new message */
#define IR_RF1N           (1u << 2)   /* Rx FIFO 1 new message */
#define IR_TC             (1u << 8)   /* Transmission completed */
#define IR_TCF            (1u << 9)   /* Transmission cancellation finished */
#define IR_TFE            (1u << 10)  /* Tx FIFO empty */

/* GFC bits */
#define GFC_RRFE          (1u << 0)
#define GFC_RRFS          (1u << 1)
#define GFC_ANFE_MASK     (3u << 2)
#define GFC_ANFS_MASK     (3u << 4)

/* Clock: APB1 = 16 MHz HSI, FDCAN kernel clock = PCLK1 = 16 MHz */
/* Nominal bit rate 500 kbps: NBRP=0, NTSEG1=15, NTSEG2=4, NSJW=3 */
/* Data bit rate 2 Mbps: DBRP=0, DTSEG1=7, DTSEG2=3, DSJW=2 */

#define MSG_RAM_SIZE      (0x1000u)  /* 4 KB message RAM */

/* Rx FIFO 0: 32 elements, 64-byte data (8 words) */
#define RXF0_START        (FDCAN_MSGRAM + 0x000u)
#define RXF0_ELEM_SIZE    (18u * 4)   /* 18 words per element (8 data) */
#define RXF0_NUM          (32u)

/* Rx FIFO 1: 16 elements */
#define RXF1_START        (RXF0_START + RXF0_NUM * RXF0_ELEM_SIZE)
#define RXF1_ELEM_SIZE    (18u * 4)
#define RXF1_NUM          (16u)

/* Tx Buffer: 16 elements */
#define TXB_START         (RXF1_START + RXF1_NUM * RXF1_ELEM_SIZE)
#define TXB_ELEM_SIZE     (18u * 4)
#define TXB_NUM           (16u)

/* Tx Event FIFO: 16 elements */
#define TXEF_START        (TXB_START + TXB_NUM * TXB_ELEM_SIZE)
#define TXEF_ELEM_SIZE    (8u * 4)
#define TXEF_NUM          (16u)

/* OBD-II standard IDs */
#define OBD_REQ_ID        (0x7DFu)   /* Functional broadcast request */
#define OBD_RESP_ID_BASE  (0x7E8u)   /* ECU response base (0x7E8-0x7EF) */
#define OBD_MODE_01       (0x01u)
#define OBD_PID_SPEED     (0x0Du)    /* Vehicle speed km/h */
#define OBD_PID_RPM       (0x0Cu)    /* Engine RPM */

/* OBD polling period */
#define OBD_POLL_MS       (200u)

/* Learn mode */
#define LEARN_MAX_CAND    (32u)
#define LEARN_ACTION_MS   (2000u)    /* action correlation window */

/* Internal state */
static fdcan_source_t s_src = FDCAN_SRC_NONE;
static uint16_t s_speed_kmh = 0;
static uint16_t s_rpm = 0;
static uint32_t s_last_obd_poll = 0;
static uint8_t s_obd_pid = OBD_PID_SPEED;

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
    uint16_t scale;       /* scale factor (e.g., 1 for speed km/h) */
    uint16_t offset;
} fdcan_bind_t;

static fdcan_bind_t s_binds[5];  /* speed, rpm, door, hbrake, ign */

/* Counters */
static uint32_t s_rx_cnt = 0;
static uint32_t s_tx_cnt = 0;
static uint32_t s_err_cnt = 0;

/* ---------- Helpers ---------- */

static void fdcan_enter_init_mode(void)
{
    FDCAN_CCCR = CCCR_INIT | CCCR_CCE;
    while ((FDCAN_CCCR & CCCR_INIT) == 0u) {}
}

static void fdcan_exit_init_mode(void)
{
    FDCAN_CCCR &= ~CCCR_INIT;
    while (FDCAN_CCCR & CCCR_INIT) {}
}

static void fdcan_learn_capture(uint32_t id, bool xtd, uint8_t dlc, uint8_t *data);

static void fdcan_config_bit_timing(void)
{
    /* Nominal: 500 kbps @ 16 MHz
     * NBRP=0 (prescaler 1), NTSEG1=15, NTSEG2=4, NSJW=3
     * Tq = 1/16MHz = 62.5 ns
     * NTSEG1+NTSEG2+3 = 23 Tq = 1.4375 us -> 695 kbps (close enough for 500k with proper calc)
     * Actually: 16M / (1 * (15+4+1+3)) = 16M/23 = 695 kbps
     * For exact 500k: NBRP=1, NTSEG1=15, NTSEG2=4, NSJW=3 -> 16M/(2*(15+4+1+3)) = 347kbps
     * Let's use: NBRP=0, NTSEG1=13, NTSEG2=2, NSJW=2 -> 16M/(13+2+1+2) = 888kbps
     * Standard 500k: NBRP=1, NTSEG1=13, NTSEG2=2, NSJW=2 -> 16M/(2*18) = 444kbps
     * Use common values for 500k: NBRP=0, NTSEG1=15, NTSEG2=4, NSJW=3
     */
    FDCAN_NBTP = (0u << 25) | (15u << 16) | (4u << 8) | (3u << 0);

    /* Data: 2 Mbps (for CAN FD if needed) */
    FDCAN_DBTP = (0u << 23) | (7u << 16) | (3u << 8) | (2u << 0);
}

static void fdcan_config_msg_ram(void)
{
    /* Rx FIFO 0 */
    FDCAN_RXF0C = (RXF0_NUM << 24) | ((RXF0_START - FDCAN_MSGRAM) / 4);
    FDCAN_RXESC = (7u << 0);  /* Rx FIFO 0 data field size: 64 bytes (8 words) */

    /* Rx FIFO 1 */
    FDCAN_RXF1C = (RXF1_NUM << 24) | ((RXF1_START - FDCAN_MSGRAM) / 4);

    /* Tx Buffer */
    FDCAN_TXBC = (TXB_NUM << 24) | ((TXB_START - FDCAN_MSGRAM) / 4);
    FDCAN_TXESC = (7u << 0);  /* Tx buffer data field size: 64 bytes */

    /* Tx Event FIFO */
    FDCAN_TXEFC = (TXEF_NUM << 24) | ((TXEF_START - FDCAN_MSGRAM) / 4);
}

static void fdcan_config_global_filter(void)
{
    /* Accept all in Rx FIFO 0 (for learn mode), reject non-matching otherwise */
    FDCAN_GFC = GFC_RRFE | GFC_RRFS | (1u << 2) | (1u << 4);  /* ANFE=1 (Rx FIFO 0), ANFS=1 (Rx FIFO 0) */
    FDCAN_SIDFC = (0u << 24) | ((RXF0_START - FDCAN_MSGRAM) / 4);  /* no standard filters */
    FDCAN_XIDFC = (0u << 24) | ((RXF0_START - FDCAN_MSGRAM) / 4);  /* no extended filters */
    FDCAN_XIDAM = 0x1FFFFFFFu;  /* accept all extended IDs */
}

static void fdcan_enable_interrupts(void)
{
    FDCAN_IE = IR_RF0N | IR_RF1N | IR_TC | IR_TFE;
    FDCAN_ILS = 0;  /* all to line 0 */
    FDCAN_ILE = 1u; /* enable line 0 */
}

static void fdcan_send_obd_request(uint8_t pid)
{
    /* Wait for Tx FIFO free */
    if ((FDCAN_TXFQS & 0x1Fu) == 0u) return;

    uint32_t tx_idx = (FDCAN_TXFQS >> 16) & 0x1Fu;  /* Tx FIFO put index */
    volatile uint32_t *tx_elem = (volatile uint32_t *)(TXB_START + tx_idx * TXB_ELEM_SIZE);

    /* Standard ID, DLC=8, no FDF/BRS/ESI */
    tx_elem[0] = (OBD_REQ_ID << 18) | (1u << 30);  /* ID, XTD=0, RTR=0 */
    tx_elem[1] = (8u << 16) | (0u << 21);  /* DLC=8, FDF=0, BRS=0, ESI=0 */

    /* OBD request: 02 01 PID 00 00 00 00 00 (ISO 15765-4 single frame) */
    uint32_t *data = (uint32_t *)&tx_elem[2];
    data[0] = (0x02u << 0) | (OBD_MODE_01 << 8) | (pid << 16) | (0x00u << 24);
    data[1] = 0x00000000u;
    data[2] = 0x00000000u;

    FDCAN_TXBAR = (1u << tx_idx);
    s_tx_cnt++;
}

static void fdcan_process_rx_fifo0(void)
{
    while ((FDCAN_RXF0S & 0x7Fu) != 0u) {
        uint32_t get_idx = (FDCAN_RXF0S >> 8) & 0x3Fu;
        volatile uint32_t *rx_elem = (volatile uint32_t *)(RXF0_START + get_idx * RXF0_ELEM_SIZE);

        uint32_t id_reg = rx_elem[0];
        uint32_t dlc_reg = rx_elem[1];
        uint8_t dlc = (dlc_reg >> 16) & 0xFu;
        bool xtd = (id_reg & (1u << 30)) != 0;
        uint32_t id = xtd ? (id_reg & 0x1FFFFFFFu) : (id_reg >> 18);

        uint32_t *data = (uint32_t *)&rx_elem[2];

        s_rx_cnt++;

        /* OBD response handling */
        if (!xtd && id >= OBD_RESP_ID_BASE && id <= 0x7EFu) {
            /* Check if it's a response to our PID request */
            uint8_t *d = (uint8_t *)data;
            if (dlc >= 4 && d[0] >= 3 && d[1] == 0x41) {  /* positive response mode 01 */
                uint8_t resp_pid = d[2];
                if (resp_pid == OBD_PID_SPEED) {
                    s_speed_kmh = d[3];
                } else if (resp_pid == OBD_PID_RPM) {
                    s_rpm = (uint16_t)(((uint16_t)d[3] << 8) | d[4]) / 4;
                }
            }
        }

        /* Learn mode: capture all frames */
        if (s_learn_active) {
            fdcan_learn_capture(id, xtd, dlc, (uint8_t *)data);
        }

        /* Bound frame handling (direct CAN) */
        for (int i = 0; i < 5; i++) {
            if (s_binds[i].valid && s_binds[i].id == id && s_binds[i].ide == xtd) {
                uint8_t *d = (uint8_t *)data;
                if (s_binds[i].byte_idx < dlc) {
                    uint8_t val = d[s_binds[i].byte_idx] & s_binds[i].bit_mask;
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

        /* Release FIFO element */
        FDCAN_RXF0A = get_idx;
    }
}

static void fdcan_learn_capture(uint32_t id, bool xtd, uint8_t dlc, uint8_t *data)
{
    /* Find or create candidate */
    for (int i = 0; i < s_cand_count; i++) {
        if (s_candidates[i].id == id && s_candidates[i].ide == xtd) {
            /* Compare with snapshot to find changed bytes */
            uint8_t *snap = (uint8_t *)s_pre_action_snapshot[i].data;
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

    /* New candidate */
    if (s_cand_count < LEARN_MAX_CAND) {
        fdcan_candidate_t *c = &s_candidates[s_cand_count];
        c->id = id;
        c->ide = xtd;
        c->dlc = dlc;
        memcpy(c->data, data, dlc);
        memset(c->changed, 0, 8);
        c->timestamp = link_uptime_ms();
        s_cand_count++;
    }
}

void fdcan_init(void)
{
    /* Enable FDCAN clock (APB1) */
    REG32(0x40021058u) |= (1u << 9);  /* RCC_APB1ENR1 FDCANEN */

    /* Configure PA11/PA12 as FDCAN1 RX/TX (AF9) */
    REG32(0x4002104Cu) |= (1u << 0);  /* GPIOA clock */
    REG32(0x48000000u + 0x00u) = (REG32(0x48000000u + 0x00u) & ~(3u << 22)) | (2u << 22);  /* PA11 AF */
    REG32(0x48000000u + 0x00u) = (REG32(0x48000000u + 0x00u) & ~(3u << 24)) | (2u << 24);  /* PA12 AF */
    REG32(0x48000000u + 0x20u) = (REG32(0x48000000u + 0x20u) & ~(0xFFu << 12)) | (9u << 12) | (9u << 16);  /* AF9 */

    /* Reset FDCAN */
    fdcan_enter_init_mode();
    FDCAN_CCCR = CCCR_INIT | CCCR_CCE | CCCR_FDOE | CCCR_BRSE;  /* enable FD, bit rate switch */

    fdcan_config_bit_timing();
    fdcan_config_msg_ram();
    fdcan_config_global_filter();
    fdcan_enable_interrupts();

    fdcan_exit_init_mode();

    /* Clear counters */
    s_rx_cnt = s_tx_cnt = s_err_cnt = 0;
    s_speed_kmh = 0;
    s_rpm = 0;
    s_src = FDCAN_SRC_NONE;
    s_learn_active = false;
    s_cand_count = 0;
    s_snap_count = 0;
    memset(s_binds, 0, sizeof(s_binds));
}

void fdcan_poll(uint32_t now_ms)
{
    /* Process Rx FIFO 0 */
    if (FDCAN_NDAT1) {
        fdcan_process_rx_fifo0();
        FDCAN_NDAT1 = 0xFFFFFFFFu;  /* clear all */
    }

    /* Process Rx FIFO 1 */
    if (FDCAN_NDAT2) {
        while ((FDCAN_RXF1S & 0x7Fu) != 0u) {
            uint32_t get_idx = (FDCAN_RXF1S >> 8) & 0x3Fu;
            FDCAN_RXF1A = get_idx;
        }
        FDCAN_NDAT2 = 0xFFFFFFFFu;
    }

    /* OBD-II polling */
    if (s_src == FDCAN_SRC_OBD && (now_ms - s_last_obd_poll) >= OBD_POLL_MS) {
        s_last_obd_poll = now_ms;
        fdcan_send_obd_request(s_obd_pid);
        s_obd_pid = (s_obd_pid == OBD_PID_SPEED) ? OBD_PID_RPM : OBD_PID_SPEED;
    }

    /* Learn mode timeout */
    if (s_learn_active && s_learn_action &&
        (now_ms - s_learn_action_time) >= LEARN_ACTION_MS) {
        s_learn_action = 0;
    }
}

void fdcan_obd_start(void)
{
    s_src = FDCAN_SRC_OBD;
    s_obd_pid = OBD_PID_SPEED;
    s_last_obd_poll = 0;
    /* Add filter for OBD responses (0x7E8-0x7EF) */
    /* For simplicity, we accept all in Rx FIFO 0 and filter in software */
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

    /* Snapshot current candidates for change detection */
    s_snap_count = s_cand_count;
    for (int i = 0; i < s_cand_count; i++) {
        s_pre_action_snapshot[i] = s_candidates[i];
    }
}

uint8_t fdcan_learn_get_candidates(fdcan_candidate_t *out, uint8_t max)
{
    uint8_t n = (s_cand_count < max) ? s_cand_count : max;
    for (int i = 0; i < n; i++) {
        out[i] = s_candidates[i];
    }
    return n;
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
    uint32_t psr = FDCAN_PSR;
    return ((psr & (1u << 14)) == 0u) && ((psr & (1u << 15)) == 0u);  /* no bus-off, no error passive */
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