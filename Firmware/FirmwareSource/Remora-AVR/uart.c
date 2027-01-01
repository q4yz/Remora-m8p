#include "uart.h"
#include "remoraUart.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#define RX_SIZE     64                      // powers of 2
#define TX_SIZE     128

typedef struct
{
    volatile uint8_t rxHead, rxTail;
    volatile uint8_t txHead, txTail;
    volatile uint16_t errors;
    uint8_t rx[RX_SIZE];
    uint8_t tx[TX_SIZE];
} ring_t;

static ring_t ring[2];

// U2X: baud = F_CPU / 8 / (UBRR + 1), 16 MHz / 8 / 4 = 500 kbaud exactly
#define UBRR_VALUE  ((F_CPU / 8UL / RU_BAUD) - 1)


void uartInit(void)
{
    UBRR0 = UBRR_VALUE;
    UCSR0A = _BV(U2X0);
    UCSR0C = _BV(UCSZ01) | _BV(UCSZ00);     // 8N1
    UCSR0B = _BV(RXEN0) | _BV(TXEN0) | _BV(RXCIE0);

    UBRR1 = UBRR_VALUE;
    UCSR1A = _BV(U2X1);
    UCSR1C = _BV(UCSZ11) | _BV(UCSZ10);
    UCSR1B = _BV(RXEN1) | _BV(TXEN1) | _BV(RXCIE1);
    // no pull up on RX1 (PD2): it would feed 5 V into the host's 3.3 V TX pin. An open header gives
    // noise at most, the CRC rejects it
}


static inline void rxByte(ring_t* r, uint8_t status, uint8_t b)
{
    if (status & (_BV(FE0) | _BV(DOR0))) r->errors++;  // same bit positions in UCSR1A
    uint8_t next = (uint8_t)((r->rxHead + 1) & (RX_SIZE - 1));
    if (next == r->rxTail) { r->errors++; return; }
    r->rx[r->rxHead] = b;
    r->rxHead = next;
}

ISR(USART0_RX_vect)
{
    uint8_t s = UCSR0A;
    rxByte(&ring[0], s, UDR0);
}

ISR(USART1_RX_vect)
{
    uint8_t s = UCSR1A;
    rxByte(&ring[1], s, UDR1);
}

ISR(USART0_UDRE_vect)
{
    ring_t* r = &ring[0];
    if (r->txHead == r->txTail) { UCSR0B &= (uint8_t)~_BV(UDRIE0); return; }
    UDR0 = r->tx[r->txTail];
    r->txTail = (uint8_t)((r->txTail + 1) & (TX_SIZE - 1));
}

ISR(USART1_UDRE_vect)
{
    ring_t* r = &ring[1];
    if (r->txHead == r->txTail) { UCSR1B &= (uint8_t)~_BV(UDRIE1); return; }
    UDR1 = r->tx[r->txTail];
    r->txTail = (uint8_t)((r->txTail + 1) & (TX_SIZE - 1));
}


int uartRead(uint8_t u)
{
    ring_t* r = &ring[u];
    if (r->rxHead == r->rxTail) return -1;
    uint8_t b = r->rx[r->rxTail];
    r->rxTail = (uint8_t)((r->rxTail + 1) & (RX_SIZE - 1));
    return b;
}


uint8_t uartTxFree(uint8_t u)
{
    ring_t* r = &ring[u];
    return (uint8_t)((r->txTail - r->txHead - 1) & (TX_SIZE - 1));
}


uint8_t uartWrite(uint8_t u, const uint8_t* p, uint8_t n)
{
    ring_t* r = &ring[u];
    if (uartTxFree(u) < n) return 0;
    for (uint8_t i = 0; i < n; i++)
    {
        r->tx[r->txHead] = p[i];
        r->txHead = (uint8_t)((r->txHead + 1) & (TX_SIZE - 1));
    }
    if (u == 0) UCSR0B |= _BV(UDRIE0);
    else UCSR1B |= _BV(UDRIE1);
    return n;
}


uint16_t uartErrors(uint8_t u)
{
    uint16_t e;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { e = ring[u].errors; }
    return e;
}
