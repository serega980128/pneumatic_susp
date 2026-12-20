#ifndef JOURNAL_H
#define JOURNAL_H

#include <stdint.h>
#include <stdbool.h>

/* Event journal (F6): ring buffer in STM32 CCM SRAM (CPU-only, survives warm
 * reset; STM32G431 has no backup SRAM at 0x40002C00 - that address bus-faults).
 * No flash wear on normal operation. Critical events flushed to flash pages 62/63.
 * Format: 32 bytes per entry, 127 entries = 4064 B (+4 B header fits 4 KB).
 * ESP32 mirrors to LittleFS for long-term storage. */

#define JOURNAL_MAX_ENTRIES   127u  /* 4 B header + 127*32 fits in 4 KB */
#define JOURNAL_ENTRY_SIZE    32u
#define JOURNAL_BKP_SRAM_BASE (0x10000000u)  /* STM32G431 CCM SRAM 10 KB at 0x10000000 */

/* Event codes (extend LINK_ERR_*) */
typedef enum {
    JEV_NONE = 0,
    JEV_POWER_ON        = 1,   /* cold POR */
    JEV_POWER_CYCLE     = 2,   /* warm reset */
    JEV_CALIB_START     = 3,
    JEV_CALIB_POINT     = 4,   /* corner, point, raw, mm */
    JEV_CALIB_COMPLETE  = 5,
    JEV_CALIB_ABORT     = 6,
    JEV_PROFILE_CHANGE  = 7,   /* old, new, source (auto/web) */
    JEV_SERVICE_ENTER   = 8,
    JEV_SERVICE_EXIT    = 9,
    JEV_COMP_START      = 10,
    JEV_COMP_STOP       = 11,
    JEV_COMP_FAULT      = 12,  /* code: temp/dry/overcurrent */
    JEV_COMP_FAULT_CLR  = 13,
    JEV_COMP_UNLOAD     = 14,
    JEV_VAG_MODE_ON     = 15,
    JEV_VAG_MODE_OFF    = 16,
    JEV_LIFT_DROOP      = 17,  /* corner, pressure */
    JEV_HEIGHT_RANGE    = 18,  /* corner, raw */
    JEV_CALIB_INVALID   = 19,  /* corner */
    JEV_ADC_FAULT       = 20,  /* channel, type (low/high) */
    JEV_I2C_FAULT       = 21,
    JEV_CAN_FAULT       = 22,
    JEV_BUTTON_STUCK    = 23,  /* corner, up/dn */
    JEV_VALVE_FAULT     = 24,  /* output, type (open/short) */
    JEV_PASM_FAULT      = 25,  /* corner, type */
    JEV_FLASH_FAULT     = 26,  /* CRC/page error */
    JEV_WDT_RESET       = 27,  /* IWDG reset */
    JEV_DIAG_FAIL       = 28,  /* cold-start diag mask */
    JEV_USER_CLEAR      = 29,  /* journal cleared from web (SERVICE) */
    JEV_FACTORY_RESET   = 30,  /* settings factory reset */
    JEV_OTA_STM32       = 31,  /* STM32 OTA applied */
    JEV_OTA_ESP         = 32,  /* ESP32 OTA applied */
} journal_event_t;

/* Entry layout (packed, 32 bytes):
 *  u32 tick_ms      - link_uptime_ms()
 *  u16 event        - journal_event_t
 *  u16 corner       - 0..3 (FL/FR/RL/RR) or 0xFFFF
 *  u16 data0        - event-specific
 *  u16 data1
 *  u16 data2
 *  u16 data3
 *  u16 vcar_mv      - battery voltage at event
 *  u16 speed_kmh    - vehicle speed (0 if no CAN)
 *  u16 profile      - active profile 0..3
 *  u16 crc16        - CRC16 of above 28 bytes
 */

typedef struct __attribute__((packed)) {
    uint32_t tick_ms;
    uint16_t event;
    uint16_t corner;
    uint16_t data0;
    uint16_t data1;
    uint16_t data2;
    uint16_t data3;
    uint16_t vcar_mv;
    uint16_t speed_kmh;
    uint16_t profile;
    uint16_t crc16;
} journal_entry_t;

void journal_init(void);                    /* restore from BKP SRAM, verify CRC */
void journal_log(journal_event_t ev,
                 uint8_t corner,
                 uint16_t d0, uint16_t d1, uint16_t d2, uint16_t d3); /* auto CRC */
uint8_t journal_get_entries(journal_entry_t *out, uint8_t max, uint8_t offset); /* newest first */
uint8_t journal_count(void);
void journal_clear(void);                   /* clear BKP SRAM (SERVICE only) */
bool journal_flush_to_flash(void);          /* write critical page to flash p62/63 */
void journal_load_from_flash(void);         /* restore from flash on cold POR if BKP lost */

#endif