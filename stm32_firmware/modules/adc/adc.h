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
 * Returns current in mA. Coefficients per Infineon BTS6143D datasheet:
 * IS = k_IL * I_load; k_IL typ 2000 (I_load = IS * 2000).
 * IS pin voltage: V_IS = I_IS * R_sense (R_sense=100 Ohm on board).
 * ADC: V = counts * 3.3V / 4095.
 * I_load (mA) = (counts * 3.3 / 4095 / 100) * 2000 * 1000 = counts * 161.1
 * We'll calibrate per board; start with 161 mA/count.
 * Tare at power-on (with rails off) to compensate for offset/fan. */
uint16_t adc_ipasm_ma(void);    /* mux ch9 -> mA */
uint16_t adc_ivalves_ma(void);  /* mux ch10 -> mA */
void adc_current_tare(void);    /* call with PC4/PC5 off to zero offsets */

#endif
