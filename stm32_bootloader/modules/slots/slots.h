#ifndef SLOTS_H
#define SLOTS_H

#include <stdint.h>

/* Flash map (128 KB, 2 KB pages):
 *   boot     0x08000000  8 KB
 *   slot A   0x08002000  58 KB
 *   slot B   0x08010800  58 KB
 *   settings 0x0801F000  4 KB (pages 62/63, written by app only)
 * Each slot: 512 B header area at slot base, image (vector table
 * first) right after it. 512 = VTOR alignment for the 86-vector
 * table on ARMv7-M: an image at +64 would have its VTOR write
 * masked down to the slot base, vector fetches would land in the
 * header (zeros) and the first SysTick would HardFault.
 * Header is the commit record: hdr_crc32 is programmed LAST, so a
 * power loss anywhere during update leaves the header invalid and
 * the other slot boots. */
#define SLOT_A_BASE   (0x08002000u)
#define SLOT_B_BASE   (0x08010800u)
#define SLOT_SIZE     (0xE800u)                 /* 58 KB */
#define SLOT_HDR_SIZE (512u)
#define SLOT_IMG_CAP  (SLOT_SIZE - SLOT_HDR_SIZE)
#define SLOT_IMG_A    (SLOT_A_BASE + SLOT_HDR_SIZE)
#define SLOT_IMG_B    (SLOT_B_BASE + SLOT_HDR_SIZE)
#define SLOT_MAGIC    (0x41425331u)             /* "ABS1" */
#define SLOT_NONE     (0xFFu)

typedef struct {
    uint32_t magic;
    uint32_t seq;          /* assigned by bootloader at commit, monotonic */
    uint32_t image_size;   /* bytes, from image base */
    uint32_t image_crc32;  /* CRC32-IEEE over flash image bytes */
    uint32_t hdr_crc32;    /* CRC32 over header with this field = 0; commit */
    uint32_t reserved[11];
} slot_hdr_t;              /* exactly 64 bytes */

typedef struct {
    uint8_t  hdr_valid[2];
    uint32_t seq[2];
    uint32_t image_size[2];
    uint8_t  active;       /* 0 = A, 1 = B, SLOT_NONE = no valid header */
    uint8_t  target;       /* slot an update must write */
} slots_info_t;

/** Header-only scan (magic + hdr_crc + size bounds). No image CRC. */
void slots_scan(slots_info_t *out);

/** Full boot validation: newest header first, image CRC32 + vector
 * sanity; falls back to the other slot. Set *slot_out on success. */
int slots_pick_boot(uint8_t *slot_out);

uint32_t slots_base(uint8_t slot);
uint32_t slots_img_base(uint8_t slot);

/** Program the slot header (hdr_crc dword last). Assumes the slot
 * pages were just erased. Verifies the image CRC from flash before
 * committing. Returns 0 on failure (header stays invalid). */
int slots_commit(uint8_t slot, uint32_t image_size, uint32_t image_crc32);


#endif
