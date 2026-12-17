#include "delay.h"

void delay_ms(uint32_t ms)
{
    while (ms--) {
        volatile uint32_t d = 4000u;   /* rough ~1 ms @ 16 MHz */
        while (d--) { }
    }
}