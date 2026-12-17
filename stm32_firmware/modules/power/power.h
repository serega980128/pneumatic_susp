#ifndef POWER_H
#define POWER_H

#include <stdint.h>

void power_init(void);
void power_pasm_set(uint8_t on);   /* PC4 -> BTS6143D U11 (PASM supply) */
void power_valves_set(uint8_t on); /* PC5 -> BTS6143D U10 (valves supply) */

#endif
