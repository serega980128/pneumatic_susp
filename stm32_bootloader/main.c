#include "slots.h"
#include "update.h"
#include "uart3.h"
#include <stdint.h>

#define REG32_BM(addr) (*(volatile uint32_t *)(addr))

#define UPDATE_FLAG_ADDR (*(volatile uint32_t *)0x20007000u) /* SRAM survives warm reset */
#define SCB_VTOR_BM      REG32_BM(0xE000ED08u)

#define UPDATE_MAGIC     (0xB00710ADu)

static void jump_to_app(uint32_t img_base)
{
    uint32_t msp = *(volatile uint32_t *)img_base;
    uint32_t rst = *(volatile uint32_t *)(img_base + 4u);
    typedef void (*app_reset_t)(void);
    __asm volatile ("cpsid i" ::: "memory");
    __asm volatile ("cpsie i" ::: "memory"); /* app must run with IRQs on (SysTick) */
    SCB_VTOR_BM = img_base;
    __asm volatile ("msr msp, %0" :: "r"(msp) : "memory");
    ((app_reset_t)rst)();
}

/* Validate slots (CRC + vectors, newest first, fallback to the other
 * slot). Jumps into the app on success; returns 0 if nothing boots. */
static int try_jump_app(void)
{
    uint8_t slot = 0u;
    if (!slots_pick_boot(&slot)) {
        return 0;
    }
    jump_to_app(slots_img_base(slot));
    return 1; /* unreachable unless the app reset vector returns */
}

int main(void)
{
    uart3_init();
    int forced = (UPDATE_FLAG_ADDR == UPDATE_MAGIC);
    UPDATE_FLAG_ADDR = 0;
    if (forced) {
        update_init();
        update_run(); /* returns on DONE (state 250) or pre-BEGIN timeout */
    }
    if (try_jump_app()) {
        for (;;) {
        }
    }
    /* No bootable image: stay in update mode and service the host
     * until a valid slot appears (e.g. after the bootloader itself
     * was flashed over ST-Link). */
    for (;;) {
        update_init();
        update_run();
        if (try_jump_app()) {
            break;
        }
    }
    for (;;) {
    }
}
