#ifndef ADC_H
#define ADC_H

#include <stdint.h>

void adc_init(void);
/* Read mux channel ch (0..15) via PB11/ADC1_IN14, returns ADC counts 0..4095. */
uint16_t adc_mux_read(uint8_t ch);
/* Board voltage from mux ch8 (V_CAR divider 68k/10k -> x7.8), millivolts. */
uint16_t adc_vcar_mv(void);
uint32_t adc_counts_to_mv(uint16_t counts);

/* Current sense via BTS6143D IS pins (mux ch9=I_PASM, ch10=I_VALVES).
 * Datasheet BTS6143D: k_ILIS = I_load/I_IS typ 10000 (IL=0.5..2.5A, 25C).
 * Board: R_sense R23/R32 = 3.6 kOhm (IS -> GNDA), ADC 12-bit 3.3V:
 * I_load[mA] = counts * (3300/4095) / 3600 * 10000 = counts * 2.24.
 * Tare at power-on (rails off) compensates the zero offset. */
uint16_t adc_is_ma_from_counts(uint32_t counts); /* counts delta -> mA */
uint16_t adc_ipasm_ma(void);    /* mux ch9 -> mA */
uint16_t adc_ivalves_ma(void);  /* mux ch10 -> mA */
void adc_current_tare(void);    /* call with PC4/PC5 off to zero offsets */

#endif
