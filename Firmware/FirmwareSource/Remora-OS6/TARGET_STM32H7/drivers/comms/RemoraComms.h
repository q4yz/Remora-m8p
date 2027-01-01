#ifndef REMORASPI_H
#define REMORASPI_H

#include "mbed.h"
#include "configuration.h"
#include "remora.h"

#include "stm32h7xx_hal.h"

#include "modules/module.h"
#include "drivers/remoraLink/RemoraLink.h"

/***********************************************************************
    SPI slave link to the host for STM32H7 boards: the hardware side.

    The frame handling (queue, torn frames, re-align, link status,
    statistics) is RemoraLink, shared by every MCU family; this class is
    the SPI / DMA / NSS pin part of it (LinkHardware) and the servo
    thread module that updates the link status.
************************************************************************/

class RemoraComms : public Module, public LinkHardware, public RemoraLink
{
    private:

        SPI_TypeDef*        spiType;
        SPI_HandleTypeDef   spiHandle;
        DMA_HandleTypeDef   hdma_spi_tx;
        DMA_HandleTypeDef   hdma_spi_rx;

        volatile txData_t*  ptrTxData;
        txData_t            spiTxBuffer;        // DMA source: snapshot of ptrTxData with byte-63 CRC-8 (heap: AXI SRAM)
        rxData_t            spiRxBuffer;        // DMA target, rewritten by every transfer (heap: AXI SRAM)

        bool                uploadMode;         // SD upload in progress
        bool                initialised;        // init() ran once, re-inits (re-align) are silent
        bool                supported;          // a SPI / NSS pair this driver knows

        GPIO_TypeDef*       nssPort;
        uint16_t            nssMask;
        uint32_t            cfg1;               // CFG1 / CFG2 as HAL_SPI_Init left them (rearm)
        uint32_t            cfg2;

        PinName             interruptPin;
        InterruptIn         slaveSelect;

        void NSSinterrupt(void);
        void startTransfer(void);
        void resetSpi(void);

    public:

        RemoraComms(volatile rxData_t*, volatile txData_t*, SPI_TypeDef*, PinName);

        virtual void update(void);      // servo thread

        void init(void);
        void start(void);
        void SPItasks(void) { this->tasks(); }
        void setUploadMode(bool mode) { this->uploadMode = mode; }
        void stopDMA(void) { this->stopLink(); }
        void restartDMA(void) { this->restartLink(); }

        // LinkHardware
        virtual uint32_t dmaRemaining(void);
        virtual bool nssHigh(void);
        virtual void rearm(void);
        virtual void restart(void);
        virtual void stop(void);
        virtual uint32_t millis(void);
};

#endif
