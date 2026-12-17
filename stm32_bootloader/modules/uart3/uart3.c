#include "uart3.h"
#include <stddef.h>

#define REG32(addr) (*(volatile uint32_t *)(addr))

#define RCC_AHB2ENR   REG32(0x4002104Cu)
#define RCC_APB1ENR1  REG32(0x40021058u)

#define GPIOC_MODER   REG32(0x48000800u + 0x00u)
#define GPIOC_OSPEEDR REG32(0x48000800u + 0x08u)
#define GPIOC_AFRH    REG32(0x48000800u + 0x24u)

#define USART3_BASE   0x40004800u
#define USART3_CR1    REG32(USART3_BASE + 0x00u)
#define USART3_BRR    REG32(USART3_BASE + 0x0Cu)
#define USART3_ISR    REG32(USART3_BASE + 0x1Cu)
#define USART3_TDR    REG32(USART3_BASE + 0x28u)
#define USART3_RDR    REG32(USART3_BASE + 0x24u)
#define USART3_ICR    REG32(USART3_BASE + 0x20u)

void uart3_init(void)
{
    RCC_AHB2ENR  |= (1u << 2);    /* GPIOC clock */
    RCC_APB1ENR1 |= (1u << 18);   /* UART4 clock */

    /* PC10/PC11 alternate function (AF7 = USART3 (test)) */
    GPIOC_MODER = (GPIOC_MODER & ~((3u << 20) | (3u << 22))) | ((2u << 20) | (2u << 22));
    GPIOC_AFRH  = (GPIOC_AFRH  & ~((0xFu << 8) | (0xFu << 12))) | ((0x7u << 8) | (0x7u << 12));
    GPIOC_OSPEEDR = (GPIOC_OSPEEDR & ~((3u << 20) | (3u << 22))) | ((3u << 20) | (3u << 22));  /* very high speed */

    USART3_BRR = 139;             /* 16 MHz / 115200 = 138.9 */
    USART3_CR1 = (1u << 0) | (1u << 2) | (1u << 3) | (1u << 29);  /* UE | RE | TE | FIFOEN */
}

void uart3_send(uint8_t b)
{
    uint32_t t = 0;
    while ((USART3_ISR & (1u << 7)) == 0u && t < 100000u) { t++; }  /* TXE, with timeout */
    USART3_TDR = b;
}
uint8_t uart3_rx_byte(uint8_t *b)
{
    if (b == NULL) {
        return 0u;
    }
    if ((USART3_ISR & (1u << 5)) == 0u) {  /* RXNE */
        return 0u;
    }
    *b = (uint8_t)(USART3_RDR & 0xFFu);
    return 1u;
}
