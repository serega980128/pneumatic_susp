#include "adc.h"
#include "buzzer.h"
#include "buttons.h"

uint8_t g_btn_a;
uint16_t g_vcar_mv;
uint16_t g_adc[13];
uint8_t g_btn_b;
#include "delay.h"
#include "i2c3.h"
#include "led.h"
#include "link.h"
#include "mpu6050.h"
#include "power.h"
#include "settings.h"
#include "uart3.h"
#include "valves.h"
#include "compressor.h"
#include "control.h"
#include "service.h"
#include "sim.h"
#include "pasm.h"
#include "fdcan.h"
#include "diag.h"
#include "journal.h"

extern uint32_t __vector_table; /* linked slot image base (ld script) */

static void iwdg_init(void)
{
    volatile uint32_t *kr = (volatile uint32_t *)0x40003000u;
    volatile uint32_t *pr = (volatile uint32_t *)0x40003004u;
    volatile uint32_t *rlr = (volatile uint32_t *)0x40003008u;
    *kr = 0x5555u;  /* unlock */
    *pr = 2u;       /* /64 -> 500 Hz */
    *rlr = 2000u;   /* 4 s */
    *kr = 0xAAAAu;  /* refresh */
    *kr = 0xCCCCu;  /* start */
}

int main(void)
{
    /* Enable FPU (full access + lazy stacking): sim plant is the first FP
     * code in this firmware — without CPACR its vpush faults NOCP (2026-12-16). */
    *(volatile uint32_t *)0xE000ED88u |= (3u << 20) | (3u << 22); /* SCB_CPACR */
    *(volatile uint32_t *)0xE000ED14u |= (1u << 1);              /* SCB_CCR LSPEN (lazy stacking enable, bit 1) */
    *(volatile uint32_t *)0xE000ED08u = (uint32_t)&__vector_table; /* SCB_VTOR = linked slot base */
    __asm volatile ("cpsie i" ::: "memory");
    iwdg_init();
    led_init();
    led_lamp_test(); /* all lamps ~300 ms at every start (WABCO-style) */
    uart3_init();
    link_init();
    i2c3_init();
    power_init();
    adc_current_tare(); /* tare current sense with rails off */
    settings_init();
    (void)buttons_init();
    (void)valves_init();
    (void)mpu6050_init();
    adc_init();
    service_init();
    compressor_init();
    control_init();
    sim_init();
    pasm_init();
    fdcan_init();
    diag_init();
    bool diag_ok = diag_cold_start();
    (void)diag_ok;
    journal_init();
    buzzer_init();
    power_valves_set(1); /* manual control path live (fail-safe handled in valves) */
    buttons_state_t bs;
    g_btn_a = 0;
    g_btn_b = 0;
    uint32_t loop_cnt = 0;
    for (;;) {
        *(volatile uint32_t *)0x40003000u = 0xAAAAu; /* IWDG refresh: loop alive */
        link_poll();
        compressor_poll();
        valves_poll();
        buzzer_poll();
        fdcan_poll(link_uptime_ms());
        if ((loop_cnt++ % 5u) != 0u) {
            delay_ms(2);
            continue;
        }
        for (uint8_t ch = 0; ch < 13u; ch++) {
            uint16_t smp = adc_mux_read(ch);
            g_adc[ch] = (uint16_t)(((uint32_t)g_adc[ch] + smp) >> 1); /* EMA alpha=0.5 */
        }
        {
            uint32_t mv = (adc_counts_to_mv(g_adc[8]) * 78u) / 10u;
            g_vcar_mv = (uint16_t)(mv > 65535u ? 65535u : mv);
        }
        if (buttons_poll(&bs)) {
            g_btn_a = bs.raw_a;
            g_btn_b = bs.raw_b;
            {
                uint8_t rg = link_remote_gpa();
                bs.up_fl |= (uint8_t)((rg >> 0) & 1u);
                bs.dn_fl |= (uint8_t)((rg >> 1) & 1u);
                bs.up_fr |= (uint8_t)((rg >> 2) & 1u);
                bs.dn_fr |= (uint8_t)((rg >> 3) & 1u);
                bs.up_rl |= (uint8_t)((rg >> 4) & 1u);
                bs.dn_rl |= (uint8_t)((rg >> 5) & 1u);
                bs.up_rr |= (uint8_t)((rg >> 6) & 1u);
                bs.dn_rr |= (uint8_t)((rg >> 7) & 1u);
                {
                    uint8_t rb = link_remote_gpb();
                    bs.up_fax |= (uint8_t)((rb >> 0) & 1u);
                    bs.dn_fax |= (uint8_t)((rb >> 1) & 1u);
                    bs.up_rax |= (uint8_t)((rb >> 2) & 1u);
                    bs.dn_rax |= (uint8_t)((rb >> 3) & 1u);
                    bs.up_all |= (uint8_t)((rb >> 4) & 1u);
                    bs.dn_all |= (uint8_t)((rb >> 5) & 1u);
                }
            }
            valves_apply_buttons(&bs);
            uint8_t any = 0;
            const uint8_t *bp = (const uint8_t *)&bs;
            for (uint32_t i = 0; i < 14u; i++) { /* decoded fields only (raw_a/raw_b follow) */
                any |= bp[i];
            }
            (void)any; /* LED1 is owned by the compressor supervisor (F1) */
        }
        sim_poll(link_uptime_ms()); /* virtual bench override (no-op unless enabled) */
        service_poll(link_uptime_ms());
        control_poll(link_uptime_ms(), &bs); /* classic F2 law (dormant until calibrated) */
        pasm_poll(link_uptime_ms());
        delay_ms(5);
    }
}
