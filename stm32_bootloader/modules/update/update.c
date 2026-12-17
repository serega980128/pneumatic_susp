#include "update.h"
#include "delay.h"
#include "slots.h"
#include "uart3.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define FLASH_KEYR      REG32(0x40022008u)
#define FLASH_SR        REG32(0x40022010u)
#define FLASH_CR        REG32(0x40022014u)
#define FLASH_CR_PG     (1u << 0)
#define FLASH_CR_PER    (1u << 1)
#define FLASH_CR_PNB_MSK (0x7Fu << 3)
#define FLASH_CR_STRT   (1u << 16)
#define FLASH_CR_LOCK   (1u << 31)
#define FLASH_SR_EOP    (1u << 0)
#define FLASH_SR_BSY    (1u << 16)
#define FLASH_SR_ERR_MSK 0x43FAu

#define PAGE_SIZE       2048u

#define LINK_HEAD       (0xAAu)
#define TYPE_PING       (1u)
#define TYPE_PONG       (2u)
#define TYPE_BEGIN      (0x10u)
#define TYPE_ACK        (0x11u)
#define TYPE_DATA       (0x12u)
#define TYPE_INFO       (0x13u)
#define TYPE_END        (0x14u)
#define TYPE_DONE       (0x15u)
#define TYPE_NACK       (0x16u)
#define TYPE_INFO_RSP   (0x17u)

enum { ST_HEAD = 0, ST_SEQ, ST_TYPE, ST_LEN, ST_PAYLOAD, ST_CRC };

static uint8_t s_state;
static uint8_t s_seq;
static uint8_t s_type;
static uint8_t s_len;
static uint8_t s_crc;
static uint8_t s_rxed;
static uint8_t s_payload[240];

static uint8_t crc8_add(uint8_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

#define GPIOC_MODER_BL REG32(0x48000800u + 0x00u)
#define GPIOC_BSRR_BL  REG32(0x48000800u + 0x18u)
static void bl_init(void) { GPIOC_MODER_BL = (GPIOC_MODER_BL & ~(3u << 12)) | (1u << 12); }
static void blink(int n)
{
    for (int i = 0; i < n; i++) {
        GPIOC_BSRR_BL = (1u << 6);
        delay_ms(150);
        GPIOC_BSRR_BL = (1u << 22);
        delay_ms(150);
    }
}

static void send_frame(uint8_t seq, uint8_t type, const uint8_t *pl, uint8_t len)
{
    uint8_t crc = 0;
    uart3_send(LINK_HEAD);
    uart3_send(seq);
    uart3_send(type);
    uart3_send(len);
    crc = crc8_add(crc, seq);
    crc = crc8_add(crc, type);
    crc = crc8_add(crc, len);
    for (uint8_t i = 0; i < len; i++) {
        uart3_send(pl[i]);
        crc = crc8_add(crc, pl[i]);
    }
    uart3_send(crc);
}

/* ---- flash ---- */

static int flash_wait_ready(void)
{
    uint32_t timeout = 4000000u;
    while ((FLASH_SR & FLASH_SR_BSY) != 0u) {
        if (--timeout == 0u) {
            return 0;
        }
    }
    return 1;
}

static int flash_no_error(void)
{
    return (FLASH_SR & FLASH_SR_ERR_MSK) == 0u;
}

static void flash_clear_flags(void)
{
    FLASH_SR = FLASH_SR_EOP | FLASH_SR_ERR_MSK;
}

static void flash_unlock(void)
{
    if ((FLASH_CR & FLASH_CR_LOCK) != 0u) {
        FLASH_KEYR = 0x45670123u;
        FLASH_KEYR = 0xCDEF89ABu;
    }
}

static int flash_erase_pages(uint32_t addr, uint32_t len)
{
    flash_unlock();
    uint32_t pages = (len + PAGE_SIZE - 1u) / PAGE_SIZE;
    uint32_t first = (addr - 0x08000000u) / PAGE_SIZE;
    for (uint32_t i = 0; i < pages; i++) {
        flash_clear_flags();
        if (!flash_wait_ready()) {
            return 0;
        }
        flash_clear_flags();
        FLASH_CR &= ~FLASH_CR_PNB_MSK;
        FLASH_CR |= ((first + i) << 3);
        FLASH_CR |= FLASH_CR_PER;
        FLASH_CR |= FLASH_CR_STRT;
        (void)FLASH_CR;
        flash_clear_flags();
        int ok = flash_wait_ready();
        FLASH_CR &= ~FLASH_CR_PER;
        if (!ok || !flash_no_error()) {
            return 0;
        }
    }
    return 1;
}

static int flash_program_dword(uint32_t addr, uint64_t val)
{
    flash_unlock();
    flash_clear_flags();
        if (!flash_wait_ready()) {
        return 0;
    }
    flash_clear_flags();
    FLASH_CR |= FLASH_CR_PG;
    (void)FLASH_CR;
    *(volatile uint32_t *)addr = (uint32_t)val;
    *(volatile uint32_t *)(addr + 4u) = (uint32_t)(val >> 32);
    int ok = flash_wait_ready() && flash_no_error();
    FLASH_CR &= ~FLASH_CR_PG;
    return ok;
}

/* ---- crc32 (IEEE, reflected) ---- */

static uint32_t crc32_add(uint32_t crc, uint8_t b)
{
    crc ^= b;
    for (int i = 0; i < 8; i++) {
        crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
    return crc;
}

/* ---- update session ---- */

static uint32_t s_total;
static uint32_t s_expect_crc;
static uint32_t s_crc32;
static uint32_t s_waddr;
static uint32_t s_img_base;
static uint8_t s_target;
static uint8_t s_wbuf[8];
static uint8_t s_wcnt;
static uint8_t s_expect_seq;
static int s_begun;

static int handle_begin(uint8_t seq)
{
    /* BEGIN v2 payload: total(4) crc32(4) target_slot(1) pad(3) */
    if (s_len != 12u) {
        return 0;
    }
    uint32_t total = (uint32_t)s_payload[0] | ((uint32_t)s_payload[1] << 8) |
                     ((uint32_t)s_payload[2] << 16) | ((uint32_t)s_payload[3] << 24);
    uint32_t crc = (uint32_t)s_payload[4] | ((uint32_t)s_payload[5] << 8) |
                   ((uint32_t)s_payload[6] << 16) | ((uint32_t)s_payload[7] << 24);
    uint8_t slot = s_payload[8];
    if (total == 0u || total > SLOT_IMG_CAP || slot > 1u) {
        return 0;
    }
    slots_info_t info;
    slots_scan(&info);
    if (slot != info.target) {
        return 0; /* host must stream the variant for the inactive slot */
    }
    uint32_t base = slots_base(slot);
    if (!flash_erase_pages(base, total + SLOT_HDR_SIZE)) {
        return 0;
    }
    s_total = total;
    s_expect_crc = crc;
    s_crc32 = 0xFFFFFFFFu;
    s_target = slot;
    s_img_base = slots_img_base(slot);
    s_waddr = s_img_base;
    s_wcnt = 0;
    s_expect_seq = (uint8_t)(seq + 1u);
    s_begun = 1;
    return 1;
}

static int handle_data(uint8_t seq)
{
    if (!s_begun || seq != s_expect_seq) {
        return 0;
    }
    uint32_t room = s_total - (s_waddr - s_img_base) - s_wcnt;
    if ((uint32_t)s_len > room) {
        return 0;
    }
    for (uint8_t i = 0; i < s_len; i++) {
        uint8_t b = s_payload[i];
        s_crc32 = crc32_add(s_crc32, b);
        s_wbuf[s_wcnt++] = b;
        if (s_wcnt == 8u) {
            uint64_t v = 0;
            for (int k = 7; k >= 0; k--) {
                v = (v << 8) | s_wbuf[k];
            }
            if (!flash_program_dword(s_waddr, v)) {
                return 0;
            }
            s_waddr += 8u;
            s_wcnt = 0;
        }
    }
    s_expect_seq = (uint8_t)(seq + 1u);
    return 1;
}

static int handle_end(void)
{
    if (!s_begun) {
        return 0;
    }
    if (s_wcnt != 0u) {
        uint8_t pad[8];
        for (int i = 0; i < 8; i++) {
            pad[i] = (i < s_wcnt) ? s_wbuf[i] : 0xFFu;
        }
        uint64_t v = 0;
        for (int k = 7; k >= 0; k--) {
            v = (v << 8) | pad[k];
        }
        if (!flash_program_dword(s_waddr, v)) {
            return 0;
        }
        s_waddr += 8u;
        s_wcnt = 0;
    }
    if ((s_crc32 ^ 0xFFFFFFFFu) != s_expect_crc) {
        return 0;
    }
    /* sanity: app vector table must look valid (guards against wrong file) */
    uint32_t msp = *(volatile uint32_t *)s_img_base;
    uint32_t rst = *(volatile uint32_t *)(s_img_base + 4u);
    if (msp < 0x20000000u || msp > 0x20008000u) {
        return 0;
    }
    if ((rst & 1u) == 0u || rst < s_img_base || rst >= s_img_base + s_total) {
        return 0;
    }
    /* Commit: slot header (seq + CRCs) programmed last, hdr_crc final. */
    return slots_commit(s_target, s_total, s_expect_crc);
}

static void dispatch_frame(void)
{
    if (s_type == TYPE_PING && s_len == 0u) {
        send_frame(s_seq, TYPE_PONG, NULL, 0);
        return;
    }
    if (s_type == TYPE_INFO && s_len == 0u) {
        /* RSP payload: target, active, a_valid, b_valid, a_seq(4), b_seq(4) */
        slots_info_t info;
        slots_scan(&info);
        uint8_t pl[12];
        pl[0] = info.target;
        pl[1] = info.active;
        pl[2] = info.hdr_valid[0];
        pl[3] = info.hdr_valid[1];
        for (uint8_t i = 0u; i < 4u; i++) {
            pl[4u + i] = (uint8_t)(info.seq[0] >> (8u * i));
            pl[8u + i] = (uint8_t)(info.seq[1] >> (8u * i));
        }
        send_frame(s_seq, TYPE_INFO_RSP, pl, sizeof(pl));
        return;
    }
    if (s_type == TYPE_BEGIN) {
        if (handle_begin(s_seq)) {
            blink(1);
            send_frame(s_seq, TYPE_ACK, NULL, 0);
        } else {
            blink(2);
            send_frame(s_seq, TYPE_NACK, NULL, 0);
        }
        return;
    }
    if (s_type == TYPE_DATA) {
        if (handle_data(s_seq)) {
            send_frame(s_seq, TYPE_ACK, NULL, 0);
        } else {
            send_frame(s_seq, TYPE_NACK, NULL, 0);
        }
        return;
    }
    if (s_type == TYPE_END) {
        if (handle_end()) {
            send_frame(s_seq, TYPE_DONE, NULL, 0);
            /* ESP drops BOOT and pulses reset; jump happens via main flow.
               Signal success by returning special state: handled in update_run. */
            s_state = 250u;
        } else {
            send_frame(s_seq, TYPE_NACK, NULL, 0);
        }
        return;
    }
}

void update_init(void)
{
    s_state = ST_HEAD;
    s_seq = 0;
    s_type = 0;
    s_len = 0;
    s_crc = 0;
    s_rxed = 0;
    s_total = 0;
    s_expect_crc = 0;
    s_crc32 = 0xFFFFFFFFu;
    s_target = 0u;
    s_img_base = SLOT_IMG_A;
    s_waddr = SLOT_IMG_A;
    s_wcnt = 0;
    s_expect_seq = 0;
    s_begun = 0;
}

void update_run(void)
{
    bl_init();
    blink(3); /* entered update mode (flag set) */
    uint32_t idle_polls = 0;
    while (s_state != 250u) {
        uint8_t b;
        if (uart3_rx_byte(&b) == 0u) {
            if (!s_begun && ++idle_polls > 200000000u) {
                return; /* host never came: main jumps to app */
            }
            continue;
        }
        idle_polls = 0;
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
            s_payload[s_rxed++] = b;
            s_crc = crc8_add(s_crc, b);
            if (s_rxed >= s_len) {
                s_state = ST_CRC;
            }
            break;
        default:
            if (b == s_crc) {
                dispatch_frame();
            }
            s_state = (s_state == 250u) ? 250u : ((b == LINK_HEAD) ? ST_SEQ : ST_HEAD);
            if (s_state == ST_SEQ) {
                s_crc = 0;
            }
            break;
        }
    }
}
