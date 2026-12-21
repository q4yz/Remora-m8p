#ifndef AMSIO_H
#define AMSIO_H

#include <stdint.h>

/***********************************************************************
    The pins of an AMS node (AMS_PROTOCOL.md), as one byte:
    port << 4 | number (PA_0 = 0x00, PB_4 = 0x14), 0xFF none. The STM32
    PinName values are the same, so the firmware passes them to mbed
    as they are; the PC test (Firmware/Tests/ams) simulates them.
************************************************************************/

#define AMS_PIN_NONE    0xFF

class AmsIo
{
public:
    virtual ~AmsIo() {}

    virtual bool pinExists(uint8_t pin) = 0;
    virtual bool pinReserved(uint8_t pin) = 0;     // the link, SWD, USB: not for the host's modules

    // pull: 0 none, 1 up, 2 down
    virtual void configureInput(uint8_t pin, uint8_t pull) = 0;
    virtual void configureOutput(uint8_t pin, bool level) = 0;
    virtual void release(uint8_t pin) = 0;          // back to an input without pull

    virtual void write(uint8_t pin, bool level) = 0;    // also from the tick interrupt
    virtual bool read(uint8_t pin) = 0;

    // analog inputs (protocol 2): an ADC channel on the pin, read 0 ... 1 (main loop only)
    virtual bool analogCapable(uint8_t pin) = 0;
    virtual void configureAnalog(uint8_t pin) = 0;
    virtual float readAnalog(uint8_t pin) = 0;
};

#endif
