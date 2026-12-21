#include "SerialCanBus.h"

#ifdef REMORA_SERIAL_NODE

#include <string.h>

SerialCanBus::SerialCanBus(PinName tx, PinName rx, int baud) :
    uart(tx, rx, baud),
    txCount(0),
    rxCount(0)
{
    serialFrameDecoderInit(&this->decoder);
}

bool SerialCanBus::start(void)
{
    this->uart.set_blocking(false);
    return true;
}

bool SerialCanBus::send(const canFrame_t& frame)
{
    uint8_t wire[SERIAL_FRAME_MAX_WIRE];
    size_t n = serialFrameEncode(frame.id, frame.extended, frame.len, frame.data, wire);
    ssize_t written = this->uart.write(wire, n);
    if (written == (ssize_t)n)
    {
        this->txCount++;
        return true;
    }
    return false;
}

bool SerialCanBus::receive(canFrame_t& frame)
{
    uint8_t byte;
    while (this->uart.readable())
    {
        if (this->uart.read(&byte, 1) != 1) break;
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
