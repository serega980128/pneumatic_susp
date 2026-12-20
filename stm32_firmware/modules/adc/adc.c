#include "adc.h"
#include "delay.h"
#include "power.h"

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define GPIOB_MODER   REG32(0x48000400u + 0x00u)
#define GPIOB_OTYPER  REG32(0x48000400u + 0x04u)
#define GPIOB_OSPEEDR REG32(0x48000400u + 0x08u)
#define GPIOB_PUPDR   REG32(0x48000400u + 0x0Cu)
#define GPIOB_BSRR    REG32(0x48000400u + 0x18u)

#define ADC1_BASE     0x50000000u
#define ADC_ISR       REG32(ADC1_BASE + 0x00u)
#define ADC_CR        REG32(ADC1_BASE + 0x08u)
#define ADC_CFGR      REG32(ADC1_BASE + 0x0Cu)
#define ADC_SMPR1     REG32(ADC1_BASE + 0x14u)
#define ADC_SMPR2     REG32(ADC1_BASE + 0x18u)
#define ADC_SQR1      REG32(ADC1_BASE + 0x30u)
#define ADC_DR        REG32(ADC1_BASE + 0x40u)

#define CR_ADEN       (1u << 0)
#define CR_ADSTART    (1u << 2)
#define CR_ADVREGEN   (1u << 28)
#define CR_DEEPPWD    (1u << 29)
#define CR_ADCAL      (1u << 31)
#define ISR_ADRDY     (1u << 0)
#define ISR_EOC       (1u << 2)

/* BTS6143D IS sense: R_sense = 100 Ohm, k_IL = 2000.
 * I_load(mA) = counts * 3300 / 4095 / 100 * 2000 = counts * 161.1
 * We'll use 161 mA/count as starting coeff; calibrate per board. */
/* k_ILIS typ 10000, R_sense = 3.6 kOhm (R23/R32): 2.24 mA per ADC count. */
#define IS_MA_PER_COUNT_NUM (224u)
#define IS_MA_PER_COUNT_DEN (100u)
static int16_t s_ipasm_offset = 0;
static int16_t s_ivalves_offset = 0;

void adc_init(void)
{
    RCC_AHB2ENR |= (1u << 13); /* ADC12 clock */
    RCC_AHB2ENR |= (1u << 1);  /* GPIOB clock (PB11/PB12-15) */
    /* PB11 analog input; PB12-15 mux selects S0-S3 outputs */
    GPIOB_MODER &= ~(3u << 22);
    GPIOB_MODER |= (3u << 22);
    GPIOB_MODER   = (GPIOB_MODER & ~((3u << 24) | (3u << 26) | (3u << 28) | (3u << 30))) |
                    ((1u << 24) | (1u << 26) | (1u << 28) | (1u << 30));
    GPIOB_OTYPER &= ~((1u << 12) | (1u << 13) | (1u << 14) | (1u << 15));
    GPIOB_OSPEEDR |= ((1u << 24) | (1u << 26) | (1u << 28) | (1u << 30));
    GPIOB_PUPDR  &= ~((3u << 22) | (3u << 24) | (3u << 26) | (3u << 28) | (3u << 30));
    GPIOB_BSRR = (0xFu << 12); /* mux ch0 default */

    /* ADC12 kernel clock: CCIPR1 ADC12SEL[29:28]=2 (SYSCLK); 0=NONE = dead ADC */
    REG32(0x40021088u) = (REG32(0x40021088u) & ~(3u << 28)) | (2u << 28);
    ADC_CR &= ~CR_DEEPPWD;
    ADC_CR |= CR_ADVREGEN;
    delay_ms(1); /* regulator settling */
    ADC_CR |= CR_ADCAL;
    {
        uint32_t t = 100000u;
        while ((ADC_CR & CR_ADCAL) != 0u && --t != 0u) {
        }
    }
    ADC_CR |= CR_ADEN;
    {
        uint32_t t = 100000u;
        while ((ADC_ISR & ISR_ADRDY) == 0u && --t != 0u) {
        }
    }
    ADC_CFGR = 0; /* single conv, 12-bit right-aligned, SW trigger */
    {
        uint32_t v = 0;
        for (int k = 0; k < 10; k++) {
            v |= (7u << (3 * k));
        }
        ADC_SMPR1 = v; /* ch0-9: 640.5 cycles */
        v = 0;
        for (int k = 0; k < 9; k++) {
            v |= (7u << (3 * k));
        }
        ADC_SMPR2 = v; /* ch10-18: 640.5 cycles (SMP14 field = bits[14:12]) */
    }
    ADC_SQR1 = (14u << 6);  /* SQ1 = ch14, L=0 */
}

uint16_t adc_mux_read(uint8_t ch)
{
    /* Board bodge: mux input I0 dead, C_FR signal rerouted to spare I13 (pin18).
       Physical channel 0 is read at select code 13; all others identity. */
    uint8_t sel = (ch == 0u) ? 13u : ch; /* bodge: C_FR mux input I0 dead, signal rerouted to pin18 (reads at code 1) */
    uint32_t bsrr = 0;
    for (int i = 0; i < 4; i++) {
        uint32_t pin = 12u + (uint32_t)i;
        if ((sel >> i) & 1u) {
            bsrr |= (1u << pin);
        } else {
            bsrr |= (1u << (pin + 16u));
        }
    }
    GPIOB_BSRR = bsrr;
    /* dummy conversion flushes the sample capacitor (mux ghosting),
       640-cycle sampling then settles the RC node by itself */
    ADC_CR |= CR_ADSTART;
    {
        uint32_t t = 200000u;
        while ((ADC_ISR & ISR_EOC) == 0u && --t != 0u) {
        }
    }
    (void)ADC_DR; /* discard dummy result: clears EOC so the wait below is genuine */
    ADC_CR |= CR_ADSTART;
    {
        uint32_t t = 200000u;
        while ((ADC_ISR & ISR_EOC) == 0u) {
            if (--t == 0u) {
                return 0;
            }
        }
    }
    return (uint16_t)(ADC_DR & 0xFFFu);
}

uint32_t adc_counts_to_mv(uint16_t counts)
{
    return ((uint32_t)counts * 3300u) / 4095u;
}

uint16_t adc_vcar_mv(void)
{
    uint32_t vbat_mv = (adc_counts_to_mv(adc_mux_read(8)) * 78u) / 10u; /* divider x7.8 */
    return (uint16_t)(vbat_mv > 65535u ? 65535u : vbat_mv);
}

/* ---- Current sense (I_PASM ch9, I_VALVES ch10) ---- */

void adc_current_tare(void)
{
    /* Called with PC4 (PASM) and PC5 (VALVES) rails OFF.
       Measures and stores offset for zero-current compensation. */
    power_pasm_set(0);
    power_valves_set(0);
    delay_ms(5); /* let caps settle */
    s_ipasm_offset = (int16_t)adc_mux_read(9);
    s_ivalves_offset = (int16_t)adc_mux_read(10);
}

uint16_t adc_is_ma_from_counts(uint32_t counts)
{
    uint32_t ma = (counts * IS_MA_PER_COUNT_NUM) / IS_MA_PER_COUNT_DEN;
    return (uint16_t)(ma > 65535u ? 65535u : ma);
}

uint16_t adc_ipasm_ma(void)
{
    int32_t counts = (int32_t)adc_mux_read(9) - (int32_t)s_ipasm_offset;
    if (counts < 0) counts = 0;
    return adc_is_ma_from_counts((uint32_t)counts);
}

uint16_t adc_ivalves_ma(void)
{
    int32_t counts = (int32_t)adc_mux_read(10) - (int32_t)s_ivalves_offset;
    if (counts < 0) counts = 0;
    return adc_is_ma_from_counts((uint32_t)counts);
}
