#include "diag.h"
#include "adc.h"
#include "link.h"
#include "mcp23017.h"
#include "pasm.h"
#include "power.h"
#include "settings.h"
#include "delay.h"
#include <string.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

/* ADC thresholds (counts, 12-bit 0-4095) */
#define ADC_RAIL_LOW_THRESH     200u    /* <200: short to GND or open (10k pull-down) */
#define ADC_RAIL_HIGH_THRESH    3900u   /* >3900: short to +5V (divider 5.6k/10k + BAT54 clamp) */
#define ADC_TCOMP_LOW_THRESH    40u     /* NTC short */
#define ADC_TCOMP_HIGH_THRESH   4050u   /* NTC open */
#define ADC_VCAR_MIN_PLAUSIBLE  500u    /* ~6V minimum plausible */
#define ADC_VCAR_MAX_PLAUSIBLE  6000u   /* ~18V maximum plausible (off charger) */

/* MUX channels (io.xlsx) */
#define MUX_CH_H_FL     2u
#define MUX_CH_H_FR     0u
#define MUX_CH_H_RL     3u
#define MUX_CH_H_RR     1u
#define MUX_CH_P_FL     6u
#define MUX_CH_P_FR     4u
#define MUX_CH_P_RL     7u
#define MUX_CH_P_RR     5u
#define MUX_CH_VCAR     8u
#define MUX_CH_IPASM    9u
#define MUX_CH_IVALVES  10u
#define MUX_CH_TCOMP    11u
#define MUX_CH_PRECV    12u

/* MUX select pins PB12-15 */
#define GPIOB_MODER   REG32(0x48000400u + 0x00u)
#define GPIOB_IDR     REG32(0x48000400u + 0x10u)
#define GPIOB_BSRR    REG32(0x48000400u + 0x18u)
#define MUX_SEL_MASK  (0xFu << 12)

/* Valve current thresholds (mA, after tare) */
#define VALVE_COIL_MIN_MA   100u   /* minimum expected coil current */
#define VALVE_COIL_MAX_MA   800u   /* maximum expected (short) */
#define PASM_STRUT_MIN_MA   50u
#define PASM_STRUT_MAX_MA   500u

/* Output pulse test duration */
#define PULSE_TEST_MS       50u

static uint32_t s_fault_mask = 0;
static uint8_t s_diag_done = 0;

/* ADC rail check for one channel */
static bool diag_adc_check_rail(uint8_t mux_ch, const char *name, uint32_t err_bit_low, uint32_t err_bit_high)
{
    uint16_t counts = adc_mux_read(mux_ch);
    if (counts < ADC_RAIL_LOW_THRESH) {
        link_error_raise(err_bit_low);
        return false;
    }
    if (counts > ADC_RAIL_HIGH_THRESH) {
        link_error_raise(err_bit_high);
        return false;
    }
    return true;
}

/* Check all ADC sensor rails */
static bool diag_check_adc_rails(void)
{
    bool ok = true;
    ok &= diag_adc_check_rail(MUX_CH_H_FL, "H_FL", DIAG_ERR_ADC_CH0, DIAG_ERR_ADC_CH0);
    ok &= diag_adc_check_rail(MUX_CH_H_FR, "H_FR", DIAG_ERR_ADC_CH1, DIAG_ERR_ADC_CH1);
    ok &= diag_adc_check_rail(MUX_CH_H_RL, "H_RL", DIAG_ERR_ADC_CH2, DIAG_ERR_ADC_CH2);
    ok &= diag_adc_check_rail(MUX_CH_H_RR, "H_RR", DIAG_ERR_ADC_CH3, DIAG_ERR_ADC_CH3);
    ok &= diag_adc_check_rail(MUX_CH_P_FL, "P_FL", DIAG_ERR_ADC_CH4, DIAG_ERR_ADC_CH4);
    ok &= diag_adc_check_rail(MUX_CH_P_FR, "P_FR", DIAG_ERR_ADC_CH5, DIAG_ERR_ADC_CH5);
    ok &= diag_adc_check_rail(MUX_CH_P_RL, "P_RL", DIAG_ERR_ADC_CH6, DIAG_ERR_ADC_CH6);
    ok &= diag_adc_check_rail(MUX_CH_P_RR, "P_RR", DIAG_ERR_ADC_CH7, DIAG_ERR_ADC_CH7);
    ok &= diag_adc_check_rail(MUX_CH_VCAR, "V_CAR", DIAG_ERR_ADC_CH8, DIAG_ERR_ADC_CH8);
    ok &= diag_adc_check_rail(MUX_CH_PRECV, "P_REC", DIAG_ERR_ADC_CH12, DIAG_ERR_ADC_CH12);

    /* T_COMPRESSOR separate thresholds */
    uint16_t tc = adc_mux_read(MUX_CH_TCOMP);
    if (tc <= ADC_TCOMP_LOW_THRESH) {
        link_error_raise(DIAG_ERR_ADC_CH11);
        ok = false;
    }
    if (tc >= ADC_TCOMP_HIGH_THRESH) {
        link_error_raise(DIAG_ERR_ADC_CH11);
        ok = false;
    }

    /* V_CAR plausibility */
    uint16_t vcar = adc_vcar_mv();
    if (vcar < ADC_VCAR_MIN_PLAUSIBLE || vcar > ADC_VCAR_MAX_PLAUSIBLE) {
        link_error_raise(DIAG_ERR_ADC_CH8);
        ok = false;
    }

    return ok;
}

/* IS tare with rails off */
static bool diag_check_is_tare(void)
{
    bool ok = true;
    power_pasm_set(0);
    power_valves_set(0);
    delay_ms(5); /* let caps settle */

    uint16_t ipasm = adc_mux_read(MUX_CH_IPASM);
    uint16_t ivalves = adc_mux_read(MUX_CH_IVALVES);

    /* Store tare offsets in ADC module (already done in adc_init) */
    /* Here we just verify they're near zero */
    if (ipasm > 50) { /* ~5 counts phantom allowed */
        link_error_raise(DIAG_ERR_ADC_CH9);
        ok = false;
    }
    if (ivalves > 50) {
        link_error_raise(DIAG_ERR_ADC_CH10);
        ok = false;
    }
    return ok;
}

/* MUX select lines check: I14/I15 on GNDA should read ~0 on all select codes */
static bool diag_check_mux_select(void)
{
    bool ok = true;
    /* Test all 16 select codes on I14 and I15 (mux_ch 14, 15) */
    for (uint8_t sel = 0; sel < 16; sel++) {
        uint32_t bsrr = 0;
        for (int i = 0; i < 4; i++) {
            uint32_t pin = 12u + (uint32_t)i;
            if ((sel >> i) & 1u) bsrr |= (1u << pin);
            else bsrr |= (1u << (pin + 16u));
        }
        GPIOB_BSRR = bsrr;
        delay_ms(1); /* mux settle */

        uint16_t c14 = adc_mux_read(14);
        uint16_t c15 = adc_mux_read(15);
        if (c14 > 100 || c15 > 100) { /* should be ~0 on GNDA */
            link_error_raise(DIAG_ERR_MUX_SEL);
            ok = false;
            break;
        }
    }
    return ok;
}

/* Digital inputs: MCP23017 @0x20 buttons stuck */
static bool diag_check_buttons_stuck(void)
{
    mcp23017_t mcp;
    mcp23017_init(&mcp, 0x20u, 0xFFu, 0xFFu); /* all inputs with pull-up */
    bool ok = true;

    /* Read GPA and GPB */
    uint8_t gpa, gpb;
    mcp23017_read(&mcp, &gpa, &gpb);

    /* Active low: 0 = pressed. If any bit stays 0 for >N sec at cold start -> stuck */
    if (gpa != 0xFF || gpb != 0xFF) {
        link_error_raise(DIAG_ERR_BTN_STUCK);
        ok = false;
    }

    /* SERVICE PA3 */
    if (REG32(0x48000000u + 0x10u) & (1u << 3)) {
        /* PA3 high = not active, OK */
    } else {
        /* If PA3 stuck low at cold start, could be DIP left on */
    }

    /* MPU INT PA8, OUT INT PB3 */
    uint32_t idr_a = REG32(0x48000000u + 0x10u);
    uint32_t idr_b = REG32(0x48000400u + 0x10u);
    if ((idr_a & (1u << 8)) == 0) {
        /* PA8 low = MPU INT active */
    }
    if ((idr_b & (1u << 3)) == 0) {
        /* PB3 low = MCP INT active */
    }

    return ok;
}

/* Valve output pulse test: each output individually, monitor I_VALVES */
static bool diag_test_valve_outputs(void)
{
    const settings_t *st = settings_get();
    bool vag = (st->ctrl_flags & SETTINGS_CTRL_VAG_MODE) ? 1u : 0u;
    bool ok = true;

    power_valves_set(1); /* enable U10 rail */
    delay_ms(10);

    /* Baseline tare with all off */
    uint16_t tare = adc_mux_read(MUX_CH_IVALVES);

    /* Test each valve output */
    /* Classic mode: GPA0-7 (UP/DN x4), GPB1, GPB2, GPB3
     * VAG mode: different mapping */
    uint8_t test_outputs[11];
    int n_outputs = 0;

    if (vag) {
        /* VAG: FL,FR,RL,RR fill, RECV fill, COMP_A, DUMP_B */
        test_outputs[n_outputs++] = 0; /* FL_FILL -> GPA0 */
        test_outputs[n_outputs++] = 2; /* FR_FILL -> GPA2 */
        test_outputs[n_outputs++] = 4; /* RL_FILL -> GPA4 */
        test_outputs[n_outputs++] = 6; /* RR_FILL -> GPA6 */
        test_outputs[n_outputs++] = 8; /* RECV_FILL -> GPB3 (bit 3 of GPB) */
        test_outputs[n_outputs++] = 8; /* COMP_A -> GPB0 (bit 0) - same encoding? */
        test_outputs[n_outputs++] = 9; /* DUMP_B -> GPB1 (bit 1) */
    } else {
        /* Classic: UP/DN x4 = GPA0-7, EXT_AIR=GPB1, COMP=GPB2, VAG_DUMP=GPB3 */
        for (int i = 0; i < 8; i++) test_outputs[n_outputs++] = i;
        test_outputs[n_outputs++] = 8;  /* GPB1 */
        test_outputs[n_outputs++] = 9;  /* GPB2 */
        test_outputs[n_outputs++] = 10; /* GPB3 */
    }

    for (int i = 0; i < n_outputs; i++) {
        uint8_t out = test_outputs[i];
        uint8_t gpa = 0, gpb = 0;
        if (out < 8) gpa = (1u << out);
        else gpb = (1u << (out - 8));

        /* Pulse output */
        mcp23017_t mcp;
        mcp23017_init(&mcp, 0x21u, 0x00u, 0x00u);
        mcp.olat_a = gpa;
        mcp.olat_b = gpb;
        mcp23017_flush(&mcp);

        delay_ms(PULSE_TEST_MS);

        uint16_t current = adc_mux_read(MUX_CH_IVALVES);
        uint16_t delta = (current > tare) ? (current - tare) : 0;
        uint16_t ma = adc_is_ma_from_counts(delta);

        if (ma < VALVE_COIL_MIN_MA) {
            link_error_raise(DIAG_ERR_VALVE_FAULT);
            ok = false;
        } else if (ma > VALVE_COIL_MAX_MA) {
            link_error_raise(DIAG_ERR_VALVE_FAULT);
            ok = false;
        }

        /* Turn off */
        mcp.olat_a = 0;
        mcp.olat_b = 0;
        mcp23017_flush(&mcp);
        delay_ms(10);
    }

    power_valves_set(0);
    return ok;
}

/* PASM output pulse test: each channel individually, monitor I_PASM */
static bool diag_test_pasm_outputs(void)
{
    bool ok = true;
    power_pasm_set(1);
    delay_ms(10);

    uint16_t tare = adc_mux_read(MUX_CH_IPASM);

    for (int c = 0; c < 4; c++) {
        pasm_set_duty(c, 100);
        delay_ms(PULSE_TEST_MS);

        uint16_t current = adc_mux_read(MUX_CH_IPASM);
        uint16_t delta = (current > tare) ? (current - tare) : 0;
        uint16_t ma = adc_is_ma_from_counts(delta);

        if (ma < PASM_STRUT_MIN_MA) {
            link_error_raise(DIAG_ERR_PASM_FAULT);
            ok = false;
        } else if (ma > PASM_STRUT_MAX_MA) {
            link_error_raise(DIAG_ERR_PASM_FAULT);
            ok = false;
        }

        pasm_set_duty(c, 0);
        delay_ms(10);
    }

    power_pasm_set(0);
    return ok;
}

/* Power rail stuck-on check */
static bool diag_check_rails_stuck(void)
{
    bool ok = true;
    power_pasm_set(0);
    power_valves_set(0);
    delay_ms(10);

    uint16_t ipasm = adc_mux_read(MUX_CH_IPASM);
    uint16_t ivalves = adc_mux_read(MUX_CH_IVALVES);

    if (ipasm > 50) {
        link_error_raise(DIAG_ERR_RAIL_STUCK);
        ok = false;
    }
    if (ivalves > 50) {
        link_error_raise(DIAG_ERR_RAIL_STUCK);
        ok = false;
    }
    return ok;
}

/* I2C bus stuck check */
static bool diag_check_i2c_bus(void)
{
    /* Try to communicate with MCP23017 @0x20 and @0x21 */
    mcp23017_t mcp1, mcp2;
    bool ok = true;

    if (mcp23017_init(&mcp1, 0x20u, 0xFFu, 0xFFu) != 0) {
        link_error_raise(DIAG_ERR_I2C_STUCK);
        ok = false;
    }
    if (mcp23017_init(&mcp2, 0x21u, 0x00u, 0x00u) != 0) {
        link_error_raise(DIAG_ERR_I2C_STUCK);
        ok = false;
    }

    /* Check SCL/SDA not stuck low */
    uint32_t idr_c = REG32(0x48000800u + 0x10u); /* GPIOC IDR */
    if ((idr_c & (1u << 8)) == 0) { /* PC8 = I2C3_SCL */
        link_error_raise(DIAG_ERR_I2C_STUCK);
        ok = false;
    }
    if ((idr_c & (1u << 9)) == 0) { /* PC9 = I2C3_SDA */
        link_error_raise(DIAG_ERR_I2C_STUCK);
        ok = false;
    }

    return ok;
}

void diag_init(void)
{
    s_fault_mask = 0;
    s_diag_done = 0;
}

bool diag_cold_start(void)
{
    if (s_diag_done) return (s_fault_mask == 0);

    bool all_ok = true;

    /* 1. ADC rails */
    all_ok &= diag_check_adc_rails();

    /* 2. IS tare (rails off) */
    all_ok &= diag_check_is_tare();

    /* 3. MUX select lines */
    all_ok &= diag_check_mux_select();

    /* 4. Digital inputs stuck */
    all_ok &= diag_check_buttons_stuck();

    /* 5. Output pulse tests (only if critical rails OK) */
    if (all_ok) {
        all_ok &= diag_test_valve_outputs();
        all_ok &= diag_test_pasm_outputs();
    }

    /* 6. Rail stuck-on check */
    all_ok &= diag_check_rails_stuck();

    /* 7. I2C bus */
    all_ok &= diag_check_i2c_bus();

    s_diag_done = 1;

    /* Save fault mask to link for web reporting */
    s_fault_mask = 0;
    /* Note: individual errors already raised via link_error_raise() */

    return all_ok;
}

void diag_hot_start_rails(void)
{
    /* Quick check: ADC rails + IS tare only */
    diag_check_adc_rails();
    diag_check_is_tare();
}

uint32_t diag_get_fault_mask(void)
{
    return s_fault_mask;
}

bool diag_is_channel_faulted(uint8_t ch)
{
    return (s_fault_mask & (1u << ch)) != 0;
}