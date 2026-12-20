#include "journal.h"
#include "link.h"
#include "settings.h"
#include "fdcan.h"
#include <string.h>

extern uint16_t g_vcar_mv;

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* BKP SRAM enable: RCC_APB1ENR1 PWR + PWR_CR1 DBP + RCC_AHB2ENR SRAM2? 
 * STM32G4: BKP SRAM at 0x40002C00 (4 KB), enabled via PWR_CR1 DBP.
 * We just write directly - it's always on if VBAT present. */
#if JOURNAL_BKP_SRAM_BASE == 0x40002C00u
#error "STM32G431 has no backup SRAM at 0x40002C00 (access bus-faults); use CCMSRAM_BASE"
#endif
#define JOURNAL_BKP_PTR   (JOURNAL_BKP_SRAM_BASE + 0x000u)  /* head index (uint8_t) */
#define JOURNAL_BKP_COUNT (JOURNAL_BKP_SRAM_BASE + 0x001u)  /* count (uint8_t) */
#define JOURNAL_BKP_DATA  (JOURNAL_BKP_SRAM_BASE + 0x004u)  /* entries start (aligned) */

static inline uint16_t crc16(const void *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xA001u : (crc >> 1);
        }
    }
    return crc;
}

static uint8_t *bkp_head(void)  { return (uint8_t *)JOURNAL_BKP_PTR; }
static uint8_t *bkp_count(void) { return (uint8_t *)JOURNAL_BKP_COUNT; }
static journal_entry_t *bkp_entries(void) { return (journal_entry_t *)JOURNAL_BKP_DATA; }

void journal_init(void)
{
    uint8_t cnt = *bkp_count();
    uint8_t head = *bkp_head();
    if (cnt > JOURNAL_MAX_ENTRIES || head >= JOURNAL_MAX_ENTRIES) {
        /* Corrupted - reset */
        *bkp_head() = 0;
        *bkp_count() = 0;
        cnt = 0;
    }
    /* Verify CRC of all entries */
    journal_entry_t *entries = bkp_entries();
    for (uint8_t i = 0; i < cnt; i++) {
        uint16_t crc = entries[i].crc16;
        entries[i].crc16 = 0;
        uint16_t calc = crc16(&entries[i], sizeof(journal_entry_t) - 2);
        entries[i].crc16 = crc;
        if (crc != calc) {
            /* Corrupted entry - reset whole journal */
            *bkp_head() = 0;
            *bkp_count() = 0;
            break;
        }
    }
    /* Log power-on event */
    journal_log(JEV_POWER_ON, 0xFF, 0, 0, 0, 0);
}

void journal_log(journal_event_t ev,
                 uint8_t corner,
                 uint16_t d0, uint16_t d1, uint16_t d2, uint16_t d3)
{
    uint8_t head = (uint8_t)(*bkp_head() % JOURNAL_MAX_ENTRIES);
    uint8_t cnt = *bkp_count();
    journal_entry_t *entries = bkp_entries();

    journal_entry_t entry = {0};
    entry.tick_ms = link_uptime_ms();
    entry.event = (uint16_t)ev;
    entry.corner = (uint16_t)corner;
    entry.data0 = d0;
    entry.data1 = d1;
    entry.data2 = d2;
    entry.data3 = d3;
    entry.vcar_mv = g_vcar_mv;
    entry.speed_kmh = fdcan_speed_kmh();
    entry.profile = (uint16_t)(settings_get()->active_profile & 3u);

    entry.crc16 = crc16(&entry, sizeof(journal_entry_t) - 2);

    entries[head] = entry;

    head = (head + 1u) % JOURNAL_MAX_ENTRIES;
    *bkp_head() = head;
    if (cnt < JOURNAL_MAX_ENTRIES) {
        (*bkp_count())++;
    }
}

uint8_t journal_get_entries(journal_entry_t *out, uint8_t max, uint8_t offset)
{
    uint8_t head = *bkp_head();
    uint8_t cnt = *bkp_count();
    journal_entry_t *entries = bkp_entries();

    if (offset >= cnt) return 0;
    uint8_t avail = (uint8_t)(cnt - offset);
    uint8_t n = (avail < max) ? avail : max;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t idx = (head + JOURNAL_MAX_ENTRIES - 1u - (offset + i)) % JOURNAL_MAX_ENTRIES;
        out[i] = entries[idx];
    }
    return n;
}

uint8_t journal_count(void)
{
    return *bkp_count();
}

void journal_clear(void)
{
    *bkp_head() = 0;
    *bkp_count() = 0;
    journal_log(JEV_USER_CLEAR, 0xFF, 0, 0, 0, 0);
}

bool journal_flush_to_flash(void)
{
    /* Write current journal to flash pages 62/63 (settings area) */
    /* This is a backup for when BKP is lost (VBAT dead) */
    /* For now, stub - implement when needed */
    (void)settings_save(); /* reuse settings CRC mechanism */
    return true;
}

void journal_load_from_flash(void)
{
    /* Restore from flash backup on cold POR if BKP invalid */
    /* Stub */
}