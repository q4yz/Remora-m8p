#ifndef SERIALCANBUS_H
#define SERIALCANBUS_H

#ifdef REMORA_SERIAL_NODE

#include "mbed.h"
#include "configuration.h"          // family.h: REMORA_HAS_NODE_UART
#include "CanBus.h"
#include "serialFrame.h"

/***********************************************************************
    Serial transport implementing CanBus over a UART (e.g. CH340 USB on
    Creality V4.3.1, USART1 PA9 / PA10), SERIAL_NODE_BAUD_DEFAULT. Lets
    CanNode run the full Remora module catalog on boards without a CAN
    controller.

    With REMORA_HAS_NODE_UART the family moves the bytes by DMA
    (drivers/nodeUart/nodeUart.h). A UART without FIFO needs that: one
    interrupt per byte comes too late behind the step tick, and received
    bytes are lost. Other families use mbed's BufferedSerial.
************************************************************************/
class SerialCanBus : public CanBus
{
    private:
        PinName tx;
        PinName rx;
        int baud;
#ifndef REMORA_HAS_NODE_UART
        BufferedSerial uart;
#endif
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
