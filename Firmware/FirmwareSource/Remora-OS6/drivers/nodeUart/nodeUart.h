#ifndef NODEUART_H
#define NODEUART_H

/***********************************************************************
    The serial node's UART, moved by DMA in both directions (families with
    REMORA_HAS_NODE_UART in family.h). Nothing here uses an interrupt, so
    neither the step tick nor anything else can make it lose a byte; the
    main loop calls all of it.
************************************************************************/

#include "mbed.h"

bool nodeUartStart(PinName tx, PinName rx, int baud);   // false: not a UART this family drives by DMA
bool nodeUartWrite(const uint8_t* data, size_t len);    // all of it, or false: no room, nothing queued
bool nodeUartRead(uint8_t* byte);                       // false: nothing received
void nodeUartService(void);                             // sends what is queued

#endif
