#ifndef UART_H
#define UART_H

#include <stdint.h>

/***********************************************************************
    USART0 (USB, CH340) and USART1 (LCD header EXP1), both at RU_BAUD,
    interrupt driven ring buffers. At 500 kbaud a byte comes every 20 us:
    the receive interrupt must run within 3 byte times (the USART holds 2
    bytes and the one shifting in), the step interrupt takes about 12 us.
************************************************************************/

#define UART_USB        0
#define UART_HEADER     1

void uartInit(void);
int uartRead(uint8_t u);                                // a byte, -1: none
uint8_t uartWrite(uint8_t u, const uint8_t* p, uint8_t n);  // all or nothing: n or 0
uint8_t uartTxFree(uint8_t u);
uint16_t uartErrors(uint8_t u);                         // overruns, framing errors, full RX buffer

#endif
