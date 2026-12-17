#ifndef LED_H
#define LED_H

#include <stdint.h>

void led_init(void);
void led_toggle(void);
void led_ready_set(uint8_t on); /* LED3/PA5: solid = healthy */
void led_compr_heat_set(uint8_t on);
void led_service_set(uint8_t on); /* LED2/PA7 service */
void led_lamp_test(void); /* all STM32 lamps ~300 ms (WABCO-style check) */
void led_error_set(uint8_t on);  /* LED4/PA6: solid = error present */

#endif
