#include "SerialCanBus.h"

#ifdef REMORA_SERIAL_NODE

#include <string.h>
#ifdef REMORA_HAS_NODE_UART
#include "drivers/nodeUart/nodeUart.h"
#endif

SerialCanBus::SerialCanBus(PinName tx, PinName rx, int baud) :
    tx(tx),
    rx(rx),
    baud(baud),
#ifndef REMORA_HAS_NODE_UART
    uart(tx, rx, baud),
#endif
    txCount(0),
    rxCount(0)
{
    serialFrameDecoderInit(&this->decoder);
}

bool SerialCanBus::start(void)
{
#ifdef REMORA_HAS_NODE_UART
    return nodeUartStart(this->tx, this->rx, this->baud);
#else
    this->uart.set_blocking(false);
    return true;
#endif
}

bool SerialCanBus::send(const canFrame_t& frame)
{
    uint8_t wire[SERIAL_FRAME_MAX_WIRE];
    size_t n = serialFrameEncode(frame.id, frame.extended, frame.len, frame.data, wire);
#ifdef REMORA_HAS_NODE_UART
    bool sent = nodeUartWrite(wire, n);
#else
    bool sent = this->uart.write(wire, n) == (ssize_t)n;
#endif
    if (sent)
    {
        this->txCount++;
        return true;
    }
    return false;
}

bool SerialCanBus::receive(canFrame_t& frame)
{
    uint8_t byte;
#ifdef REMORA_HAS_NODE_UART
    while (nodeUartRead(&byte))
    {
#else
    while (this->uart.readable())
    {
        if (this->uart.read(&byte, 1) != 1) break;
#endif
        if (serialFrameDecoderFeed(&this->decoder, byte,
                                   &frame.id, &frame.extended, &frame.len, frame.data))
        {
            this->rxCount++;
            return true;
        }
    }
    return false;
}

void SerialCanBus::service(void)
{
#ifdef REMORA_HAS_NODE_UART
    nodeUartService();
#endif
}

uint16_t SerialCanBus::getErrorCount(void)
{
    return this->decoder.errors;
}

void SerialCanBus::printStatus(void)
{
    // UART is the binary link itself; avoid printing text onto it.
}

#endif // REMORA_SERIAL_NODE
