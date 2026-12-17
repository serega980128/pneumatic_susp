#ifndef USART3_H
#define USART3_H

#include <stdint.h>

void uart3_init(void);
void uart3_send(uint8_t b);
uint8_t uart3_rx_byte(uint8_t *b);
uint8_t uart3_err_take(void);

#endif