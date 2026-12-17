#include "slots.h"

#include <stddef.h>
#include <string.h>

#define REG32_SL(addr) (*(volatile uint32_t *)(addr))

#define FLASH_KEYR_SL   REG32_SL(0x40022008u)
#define FLASH_SR_SL     REG32_SL(0x40022010u)
#define FLASH_CR_SL     REG32_SL(0x40022014u)
#define FCR_PG_SL       (1u << 0)
#define FCR_LOCK_SL     (1u << 31)
#define FSR_EOP_SL      (1u << 0)
#define FSR_BSY_SL      (1u << 16)
#define FSR_ERR_MSK_SL  (0x43FAu)

#define SLOT_MIN_IMAGE  (64u) /* at least MSP + Reset + a few vectors */

_Static_assert(sizeof(slot_hdr_t) == 64u, "slot header struct must be 64 B");

static uint32_t crc32_bytes(const uint8_t *p, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int k = 0; k < 8; k++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

static int flash_wait_ready_sl(void)
{
    uint32_t timeout = 4000000u;
    while ((FLASH_SR_SL & FSR_BSY_SL) != 0u) {
        if (--timeout == 0u) {
            return 0;
        }
    }
    return 1;
}

static void flash_clear_sl(void)
{
    FLASH_SR_SL = FSR_EOP_SL | FSR_ERR_MSK_SL;
}

static void flash_unlock_sl(void)
{
    if ((FLASH_CR_SL & FCR_LOCK_SL) != 0u) {
        FLASH_KEYR_SL = 0x45670123u;
        FLASH_KEYR_SL = 0xCDEF89ABu;
    }
}

/* Program one 8-byte dword into (erased) flash. */
static int flash_program_dword_sl(uint32_t addr, uint64_t val)
{
    flash_unlock_sl();
    flash_clear_sl();
    if (!flash_wait_ready_sl()) {
        return 0;
    }
    flash_clear_sl();
    FLASH_CR_SL |= FCR_PG_SL;
    (void)FLASH_CR_SL;
    *(volatile uint32_t *)addr = (uint32_t)val;
    *(volatile uint32_t *)(addr + 4u) = (uint32_t)(val >> 32);
    int ok = flash_wait_ready_sl() && ((FLASH_SR_SL & FSR_ERR_MSK_SL) == 0u);
    FLASH_CR_SL &= ~FCR_PG_SL;
    return ok;
}

static const slot_hdr_t *slot_hdr_ptr(uint8_t slot)
{
    return (const slot_hdr_t *)(uintptr_t)slots_base(slot);
}

static int hdr_fields_valid(const slot_hdr_t *h)
{
    if (h->magic != SLOT_MAGIC) {
        return 0;
    }
    if (h->image_size < SLOT_MIN_IMAGE || h->image_size > SLOT_IMG_CAP) {
        return 0;
    }
    slot_hdr_t tmp = *h;
    tmp.hdr_crc32 = 0u;
    return crc32_bytes((const uint8_t *)&tmp, sizeof(tmp)) == h->hdr_crc32;
}

/* Wrap-aware sequence compare: returns >0 if a is newer than b. */
static int32_t seq_diff(uint32_t a, uint32_t b)
{
    return (int32_t)(a - b);
}

uint32_t slots_base(uint8_t slot)
{
    return (slot == 1u) ? SLOT_B_BASE : SLOT_A_BASE;
}

uint32_t slots_img_base(uint8_t slot)
{
    return slots_base(slot) + SLOT_HDR_SIZE;
}

void slots_scan(slots_info_t *out)
{
    memset(out, 0, sizeof(*out));
    out->active = SLOT_NONE;
    out->target = 0u; /* A when nothing is valid yet */
    for (uint8_t s = 0u; s < 2u; s++) {
        const slot_hdr_t *h = slot_hdr_ptr(s);
        if (hdr_fields_valid(h)) {
            out->hdr_valid[s] = 1u;
            out->seq[s] = h->seq;
            out->image_size[s] = h->image_size;
        }
    }
    if (out->hdr_valid[0] != 0u && out->hdr_valid[1] != 0u) {
        out->active = (seq_diff(out->seq[1], out->seq[0]) > 0) ? 1u : 0u;
        out->target = (uint8_t)(out->active ^ 1u);
    } else if (out->hdr_valid[0] != 0u) {
        out->active = 0u;
        out->target = 1u;
    } else if (out->hdr_valid[1] != 0u) {
        out->active = 1u;
        out->target = 0u;
    }
}

static int image_valid(uint8_t slot)
{
    const slot_hdr_t *h = slot_hdr_ptr(slot);
    uint32_t base = slots_img_base(slot);
    if (crc32_bytes((const uint8_t *)(uintptr_t)base, h->image_size) != h->image_crc32) {
        return 0;
    }
    uint32_t msp = *(volatile uint32_t *)base;
    uint32_t rst = *(volatile uint32_t *)(base + 4u);
    if (msp < 0x20000000u || msp > 0x20008000u) {
        return 0;
    }
    if ((rst & 1u) == 0u || rst < base || rst >= base + h->image_size) {
        return 0;
    }
    return 1;
}

int slots_pick_boot(uint8_t *slot_out)
{
    slots_info_t info;
    slots_scan(&info);
    if (info.active == SLOT_NONE) {
        return 0;
    }
    if (image_valid(info.active)) {
        *slot_out = info.active;
        return 1;
    }
    uint8_t other = (uint8_t)(info.active ^ 1u);
    if (info.hdr_valid[other] != 0u && image_valid(other)) {
        *slot_out = other;
        return 1;
    }
    return 0;
}

int slots_commit(uint8_t slot, uint32_t image_size, uint32_t image_crc32)
{
    if (image_size < SLOT_MIN_IMAGE || image_size > SLOT_IMG_CAP) {
        return 0;
    }
    /* Refuse to commit an image that does not read back correctly. */
    uint32_t base = slots_img_base(slot);
    if (crc32_bytes((const uint8_t *)(uintptr_t)base, image_size) != image_crc32) {
        return 0;
    }
    slots_info_t info;
    slots_scan(&info);
    uint32_t seq = 1u;
    for (uint8_t s = 0u; s < 2u; s++) {
        if (info.hdr_valid[s] != 0u && seq_diff(info.seq[s], seq) >= 0) {
            seq = info.seq[s] + 1u;
        }
    }

    slot_hdr_t h;
    memset(&h, 0, sizeof(h));
    h.magic = SLOT_MAGIC;
    h.seq = seq;
    h.image_size = image_size;
    h.image_crc32 = image_crc32;
    h.hdr_crc32 = crc32_bytes((const uint8_t *)&h, sizeof(h)); /* hdr field still 0 */

    uint32_t hdr_addr = slots_base(slot);
    const uint64_t *words = (const uint64_t *)&h;
    /* Dword 2 holds hdr_crc32: program it LAST (commit point).
     * Program ALL 8 dwords (64 B struct); a partial header (tail
     * left erased 0xFF) would never pass hdr_crc validation. */
    static const uint8_t order[8] = {0u, 1u, 3u, 4u, 5u, 6u, 7u, 2u};
    for (uint32_t i = 0u; i < 8u; i++) {
        if (!flash_program_dword_sl(hdr_addr + order[i] * 8u, words[order[i]])) {
            return 0;
        }
    }
    return hdr_fields_valid(slot_hdr_ptr(slot));
}
