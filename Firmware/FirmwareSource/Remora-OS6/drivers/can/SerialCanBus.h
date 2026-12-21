#ifndef SERIALCANBUS_H
#define SERIALCANBUS_H

#ifdef REMORA_SERIAL_NODE

#include "mbed.h"
#include "CanBus.h"
#include "serialFrame.h"

#define SERIAL_NODE_BAUD_DEFAULT    1000000

/***********************************************************************
    Serial transport implementing CanBus over a UART (e.g. CH340 USB on
    Creality V4.3.1, USART1 PA9 / PA10 at 1 Mbaud). Lets CanNode run the
    full Remora module catalog on boards without a CAN controller.
************************************************************************/
class SerialCanBus : public CanBus
{
    private:
        BufferedSerial uart;
        serialFrameDecoder_t decoder;
        uint32_t txCount;
        uint32_t rxCount;

    public:
        SerialCanBus(PinName tx, PinName rx, int baud = SERIAL_NODE_BAUD_DEFAULT);
        bool start(void) override;
        bool send(const canFrame_t& frame) override;
        bool receive(canFrame_t& frame) override;
        void service(void) override;
        uint16_t getErrorCount(void) override;
        void printStatus(void) override;
};

#endif // REMORA_SERIAL_NODE
#endif
