#ifndef DISCO_UART_TX_H
#define DISCO_UART_TX_H

#include "usart.h"
#include <stdint.h>

/* Interrupt-driven non-blocking USART1 TX ring buffer (2048 bytes, power of 2).
 * Prevents printf() bursts from stalling real-time audio DMA loops. */
#define DISCO_UART_TX_SIZE  2048U

static volatile uint8_t  g_disco_uart_tx_buf[DISCO_UART_TX_SIZE];
static volatile uint32_t g_disco_uart_tx_wr = 0U;
static volatile uint32_t g_disco_uart_tx_rd = 0U;
static uint8_t           g_disco_uart_tx_ready = 0U;

static inline void disco_uart_tx_init(void)
{
    HAL_NVIC_SetPriority(USART1_IRQn, 15, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    g_disco_uart_tx_ready = 1U;
}

static inline void disco_uart_tx_flush(void)
{
    if (g_disco_uart_tx_ready && ((__get_PRIMASK() & 1U) == 0U)) {
        while (g_disco_uart_tx_rd != g_disco_uart_tx_wr ||
               !(USART1->ISR & USART_ISR_TC)) {
        }
    }
}

static inline void disco_uart_tx_put_byte(uint8_t b)
{
    if (!g_disco_uart_tx_ready || ((__get_PRIMASK() & 1U) != 0U)) {
        while (!(USART1->ISR & USART_ISR_TXE)) {
        }
        USART1->TDR = b;
        return;
    }

    while ((uint32_t)(g_disco_uart_tx_wr - g_disco_uart_tx_rd) >= DISCO_UART_TX_SIZE) {
    }
    g_disco_uart_tx_buf[g_disco_uart_tx_wr & (DISCO_UART_TX_SIZE - 1U)] = b;
    __DMB();
    g_disco_uart_tx_wr++;
    USART1->CR1 |= USART_CR1_TXEIE;
}

int __io_putchar(int ch)
{
    if (ch == '\n') {
        disco_uart_tx_put_byte('\r');
    }
    disco_uart_tx_put_byte((uint8_t)ch);
    return ch;
}

void USART1_IRQHandler(void)
{
    if ((USART1->ISR & USART_ISR_TXE) && (USART1->CR1 & USART_CR1_TXEIE)) {
        uint32_t rd = g_disco_uart_tx_rd;
        if (rd != g_disco_uart_tx_wr) {
            USART1->TDR = g_disco_uart_tx_buf[rd & (DISCO_UART_TX_SIZE - 1U)];
            g_disco_uart_tx_rd = rd + 1U;
        } else {
            USART1->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

#endif /* DISCO_UART_TX_H */
