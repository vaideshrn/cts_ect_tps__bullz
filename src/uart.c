
#include "uart.h"
#include "ch32fun.h"
#include <stdint.h>

void uart_init(void)
{
    /* Enable GPIOA and USART1 peripheral clocks (APB2) */
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA |
                      RCC_APB2Periph_USART1;

    /* PA9 -> USART1_TX: Alternate Function Push-Pull, 10 MHz output */
    GPIOA->CFGHR &= ~(0xFU << 4);
    GPIOA->CFGHR |=  (0x9U << 4);

    /* PA10 -> USART1_RX: Floating input */
    GPIOA->CFGHR &= ~(0xFU << 8);
    GPIOA->CFGHR |=  (0x4U << 8);

    /* Disable USART1 before changing configuration */
    USART1->CTLR1 &= ~(1U << 13);

    /* 8 data bits (M = 0), no parity (PCE = 0) */
    USART1->CTLR1 &= ~(1U << 12);
    USART1->CTLR1 &= ~(1U << 10);

    /* 1 stop bit (STOP[1:0] = 00 in bits [13:12]) */
    USART1->CTLR2 &= ~(0x3U << 12);

    /* 115200 baud at 72 MHz PCLK2 */
    USART1->BRR &= ~0xFFFFU;
    USART1->BRR |= (0x27U << 4) | 0x1U;

    /* Enable USART1 (UE), Transmitter (TE), and Receiver (RE) */
    USART1->CTLR1 |= (1U << 13) | (1U << 3) | (1U << 2);
}

void print_string(const char *str)
{
    while (*str)
    {
        /* Wait until Transmit Data Register Empty (TXE, bit 7) is set */
        while (!(USART1->STATR & (1U << 7)));

        /* Write character to DATAR */
        USART1->DATAR = (uint8_t)(*str++);
    }
}
