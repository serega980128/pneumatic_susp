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
    volatile uint32_t *sr = (volatile uint32_t *)0x4000300Cu;
    *kr = 0xCCCCu;  /* start: forces LSI on (PVU/RVU never clear before) */
    /* Default timeout after start is ~0.5 s: retry config until readback confirms */
    for (uint32_t attempt = 0; attempt < 3u; attempt++) {
        *kr = 0x5555u;  /* unlock */
        *pr = 4u;       /* PR=4: /64 -> 32 kHz / 64 = 500 Hz (PR=2 is /16!) */
        *rlr = 2000u;   /* 2000 / 500 Hz = 4 s */
        uint32_t t = 200000u;
        while ((*sr & 3u) != 0u && --t != 0u) { } /* bounded: PVU|RVU */
        *kr = 0xAAAAu;  /* refresh */
        if ((*pr & 7u) == 4u && (*rlr & 0xFFFu) == 2000u) {
            break;
        }
    }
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
    adc_init();
    adc_current_tare(); /* tare current sense with rails off (needs adc_init) */
    settings_init();
    (void)buttons_init();
    (void)valves_init();
    (void)mpu6050_init();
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
    uint16_t prev_btn_lm = 0xFFFFu;
    uint32_t loop_cnt = 0;
    for (;;) {
        *(volatile uint32_t *)0x40003000u = 0xAAAAu; /* IWDG refresh: loop alive */
        link_poll();
        compressor_poll();
        valves_poll();
        buzzer_poll();
        fdcan_poll(link_uptime_ms());
        if ((loop_cnt++ % 5u) != 0u) {
            /* Unsynchronised I_VALVES sample (~2-3 ms) breaks the 200 Hz PWM
             * phase lock of the 14-20 ms scan and feeds the F1 current monitor. */
            valves_current_sample(adc_mux_read(10));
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
        uint16_t lm = 0;
        if (buttons_poll(&bs)) {
            {
                /* Telemetry btn = decoded local panel bits (same order as IO BTN_NAMES) */
                lm = (uint16_t)(((uint16_t)bs.up_fl << 0) | ((uint16_t)bs.dn_fl << 1) |
                                         ((uint16_t)bs.up_fr << 2) | ((uint16_t)bs.dn_fr << 3) |
                                         ((uint16_t)bs.up_rl << 4) | ((uint16_t)bs.dn_rl << 5) |
                                         ((uint16_t)bs.up_rr << 6) | ((uint16_t)bs.dn_rr << 7) |
                                         ((uint16_t)bs.up_fax << 8) | ((uint16_t)bs.dn_fax << 9) |
                                         ((uint16_t)bs.up_rax << 10) | ((uint16_t)bs.dn_rax << 11) |
                                         ((uint16_t)bs.up_all << 12) | ((uint16_t)bs.dn_all << 13));
                g_btn_a = (uint8_t)lm;
                g_btn_b = (uint8_t)(lm >> 8);
            }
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
            uint16_t comb = (uint16_t)(((uint16_t)bs.up_fl << 0) | ((uint16_t)bs.dn_fl << 1) |
                                       ((uint16_t)bs.up_fr << 2) | ((uint16_t)bs.dn_fr << 3) |
                                       ((uint16_t)bs.up_rl << 4) | ((uint16_t)bs.dn_rl << 5) |
                                       ((uint16_t)bs.up_rr << 6) | ((uint16_t)bs.dn_rr << 7) |
                                       ((uint16_t)bs.up_fax << 8) | ((uint16_t)bs.dn_fax << 9) |
                                       ((uint16_t)bs.up_rax << 10) | ((uint16_t)bs.dn_rax << 11) |
                                       ((uint16_t)bs.up_all << 12) | ((uint16_t)bs.dn_all << 13));
            if (comb != prev_btn_lm) {
                prev_btn_lm = comb;
                // VAG: не затирать s_vag_up/dn от control, если кнопки (вкл. remote) не менялись
                valves_apply_buttons(&bs);
            }
            uint8_t any = 0;
            const uint8_t *bp = (const uint8_t *)&bs;
            for (uint32_t i = 0; i < 14u; i++) { /* decoded fields only (raw_a/raw_b follow) */
                any |= bp[i];
            }
            (void)any; /* LED1 is owned by the compressor supervisor (F1) */
        }
        sim_poll(link_uptime_ms()); /* virtual bench override (no-op unless enabled) */
        mpu6050_poll(link_uptime_ms()); /* IMU filter: roll/pitch/|a| at 50 Hz */
        service_poll(link_uptime_ms());
        control_poll(link_uptime_ms(), &bs); /* classic F2 law (dormant until calibrated) */
        pasm_poll(link_uptime_ms());
        delay_ms(5);
    }
}
