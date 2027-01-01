#include "mbed.h"
#include "RemoraComms.h"

#include "stm32h7xx_hal.h"
#include "crumb.h"

/***********************************************************************
    SPI slave link to the host for STM32H7 boards, the hardware side of
    RemoraLink (drivers/remoraLink: frame queue, torn frames, re-align,
    link status).

    - SPI4 with hardware NSS on PE11 (SCK PE12, MISO PE13, MOSI PE14, AF5):
      BTT Manta M8P V2.0, the EXP2 header pins 4, 2, 1 and 6 (the same
      header pins as SPI2 on the M8P V1);
    - SPI3 with hardware NSS on PA15 (SCK PC10, MISO PC11, MOSI PC12, AF6):
      the M8P V2.0's own "SPI" header next to the core board socket
      (build MANTA8_V2_SPI_HEADER);
    - SPI1 with hardware NSS on PA4 (SCK PA5, MISO PA6, MOSI PA7, AF5): SKR 3.

    Both DMA streams (DMA1 stream 0 RX, stream 1 TX, connected through the
    DMAMUX) run in circular mode over the 64 byte frame without interrupts,
    the rising edge of NSS marks the end of a frame. The data cache is off
    (family.h), the buffers need no cache maintenance.
************************************************************************/

#define RX_STREAM           DMA1_Stream0
#define TX_STREAM           DMA1_Stream1
// DMA1 LIFCR: every flag of stream 0 (bits 0..5) and stream 1 (bits 6..11)
#define STREAMS_CLEAR       (0x3Du | (0x3Du << 6))


RemoraComms::RemoraComms(volatile rxData_t* ptrRxData, volatile txData_t* ptrTxData, SPI_TypeDef* spiType, PinName interruptPin) :
    RemoraLink(*this, ptrRxData, spiRxBuffer.rxBuffer),
    spiType(spiType),
    ptrTxData(ptrTxData),
    uploadMode(false),
    initialised(false),
    supported(false),
    nssPort(GPIOE),
    nssMask(0),
    cfg1(0),
    cfg2(0),
    interruptPin(interruptPin),
    slaveSelect(interruptPin)
{
    crumb("RemoraComms constructor");
    this->spiHandle.Instance = this->spiType;

    IRQn_Type nssIrq = EXTI15_10_IRQn;
    if (this->spiType == SPI4 && this->interruptPin == PE_11)
    {
        this->nssPort = GPIOE;
        this->nssMask = GPIO_PIN_11;
        nssIrq = EXTI15_10_IRQn;
        this->supported = true;
    }
    else if (this->spiType == SPI3 && this->interruptPin == PA_15)
    {
        this->nssPort = GPIOA;
        this->nssMask = GPIO_PIN_15;
        nssIrq = EXTI15_10_IRQn;
        this->supported = true;
    }
    else if (this->spiType == SPI1 && this->interruptPin == PA_4)
    {
        this->nssPort = GPIOA;
        this->nssMask = GPIO_PIN_4;
        nssIrq = EXTI4_IRQn;
        this->supported = true;
    }
    else
    {
        printf("Error - STM32H7 Remora comms supports SPI4 with NSS on PE_11, SPI3 with NSS on PA_15 or SPI1 with NSS on PA_4\n");
        return;
    }

    // The NSS edge above the threads (priority 0, with the step and tick timers): the link writes
    // rxData there, and a thread must not run in the middle of rearm()
    slaveSelect.rise(callback(this, &RemoraComms::NSSinterrupt));
    HAL_NVIC_SetPriority(nssIrq, 0, 0);
    crumb("RemoraComms constructor done");
}


void RemoraComms::update()
{
    this->servoUpdate();
}


void RemoraComms::NSSinterrupt()
{
    this->frameEnd();
}


void RemoraComms::init()
{
    if (!this->supported) return;

    // also called by restartDMA to re-align, print only the first time
    bool verbose = !this->initialised;
    this->initialised = true;

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    if (this->spiType == SPI4)
    {
        if (verbose) printf("Initialising SPI4 slave\n");
        __HAL_RCC_GPIOE_CLK_ENABLE();
        // PE11 SPI4_NSS, PE12 SPI4_SCK, PE13 SPI4_MISO, PE14 SPI4_MOSI
        GPIO_InitStruct.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI4;
        HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
        __HAL_RCC_SPI4_CLK_ENABLE();
    }
    else if (this->spiType == SPI3)
    {
        if (verbose) printf("Initialising SPI3 slave\n");
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_GPIOC_CLK_ENABLE();
        // PA15 SPI3_NSS (JTDI after reset, unused: SWD stays on PA13 / PA14)
        GPIO_InitStruct.Pin = GPIO_PIN_15;
        GPIO_InitStruct.Alternate = GPIO_AF6_SPI3;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        // PC10 SPI3_SCK, PC11 SPI3_MISO, PC12 SPI3_MOSI
        GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
        HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
        // kernel clock: SPI123 runs on PLL1Q (100 MHz, system_clock.c), its reset default
        __HAL_RCC_SPI3_CLK_ENABLE();
    }
    else
    {
        if (verbose) printf("Initialising SPI1 slave\n");
        __HAL_RCC_GPIOA_CLK_ENABLE();
        // PA4 SPI1_NSS, PA5 SPI1_SCK, PA6 SPI1_MISO, PA7 SPI1_MOSI
        GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
        GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
        __HAL_RCC_SPI1_CLK_ENABLE();
    }

    this->spiHandle.Init.Mode                       = SPI_MODE_SLAVE;
    this->spiHandle.Init.Direction                  = SPI_DIRECTION_2LINES;
    this->spiHandle.Init.DataSize                   = SPI_DATASIZE_8BIT;
    this->spiHandle.Init.CLKPolarity                = SPI_POLARITY_LOW;
    this->spiHandle.Init.CLKPhase                   = SPI_PHASE_1EDGE;
    this->spiHandle.Init.NSS                        = SPI_NSS_HARD_INPUT;
    this->spiHandle.Init.BaudRatePrescaler          = SPI_BAUDRATEPRESCALER_2;
    this->spiHandle.Init.FirstBit                   = SPI_FIRSTBIT_MSB;
    this->spiHandle.Init.TIMode                     = SPI_TIMODE_DISABLE;
    this->spiHandle.Init.CRCCalculation             = SPI_CRCCALCULATION_DISABLE;
    this->spiHandle.Init.CRCPolynomial              = 0x0;
    this->spiHandle.Init.NSSPMode                   = SPI_NSS_PULSE_DISABLE;
    this->spiHandle.Init.NSSPolarity                = SPI_NSS_POLARITY_LOW;
    this->spiHandle.Init.FifoThreshold              = SPI_FIFO_THRESHOLD_01DATA;
    this->spiHandle.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    this->spiHandle.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    this->spiHandle.Init.MasterSSIdleness           = SPI_MASTER_SS_IDLENESS_00CYCLE;
    this->spiHandle.Init.MasterInterDataIdleness    = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    this->spiHandle.Init.MasterReceiverAutoSusp     = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    this->spiHandle.Init.MasterKeepIOState          = SPI_MASTER_KEEP_IO_STATE_DISABLE;
    this->spiHandle.Init.IOSwap                     = SPI_IO_SWAP_DISABLE;

    HAL_SPI_Init(&this->spiHandle);
    this->cfg1 = this->spiType->CFG1 & ~(SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
    this->cfg2 = this->spiType->CFG2;

    if (verbose) printf("Initialising DMA for the SPI link\n");

    __HAL_RCC_DMA1_CLK_ENABLE();

    this->hdma_spi_tx.Instance                 = TX_STREAM;
    this->hdma_spi_tx.Init.Request             = this->spiType == SPI4 ? DMA_REQUEST_SPI4_TX
                                               : this->spiType == SPI3 ? DMA_REQUEST_SPI3_TX : DMA_REQUEST_SPI1_TX;
    this->hdma_spi_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    this->hdma_spi_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    this->hdma_spi_tx.Init.MemInc              = DMA_MINC_ENABLE;
    this->hdma_spi_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    this->hdma_spi_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    this->hdma_spi_tx.Init.Mode                = DMA_CIRCULAR;
    this->hdma_spi_tx.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    this->hdma_spi_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    HAL_DMA_Init(&this->hdma_spi_tx);
    __HAL_LINKDMA(&this->spiHandle, hdmatx, this->hdma_spi_tx);

    this->hdma_spi_rx.Instance                 = RX_STREAM;
    this->hdma_spi_rx.Init.Request             = this->spiType == SPI4 ? DMA_REQUEST_SPI4_RX
                                               : this->spiType == SPI3 ? DMA_REQUEST_SPI3_RX : DMA_REQUEST_SPI1_RX;
    this->hdma_spi_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    this->hdma_spi_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    this->hdma_spi_rx.Init.MemInc              = DMA_MINC_ENABLE;
    this->hdma_spi_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    this->hdma_spi_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    this->hdma_spi_rx.Init.Mode                = DMA_CIRCULAR;
    this->hdma_spi_rx.Init.Priority            = DMA_PRIORITY_VERY_HIGH;
    this->hdma_spi_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

    HAL_DMA_Init(&this->hdma_spi_rx);
    __HAL_LINKDMA(&this->spiHandle, hdmarx, this->hdma_spi_rx);

    // the DMA runs without interrupts, the frame end is detected with the NSS edge
}


void RemoraComms::startTransfer()
{
    RemoraLink::prepareTxFrame(this->ptrTxData, &this->spiTxBuffer);
    HAL_SPI_TransmitReceive_DMA(&this->spiHandle, (uint8_t *)this->spiTxBuffer.txBuffer, (uint8_t *)this->spiRxBuffer.rxBuffer, SPI_BUFF_SIZE);

    // HAL enables the DMA and SPI interrupts for its callbacks, they are not used and stay off
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
    this->spiType->IER = 0;
}


void RemoraComms::start()
{
    this->ptrTxData->header = PRU_DATA;
    this->startTransfer();
}


uint32_t RemoraComms::dmaRemaining()
{
    return __HAL_DMA_GET_COUNTER(&this->hdma_spi_rx);
}


bool RemoraComms::nssHigh()
{
    return (this->nssPort->IDR & this->nssMask) != 0;
}


uint32_t RemoraComms::millis()
{
    return HAL_GetTick();
}


void RemoraComms::resetSpi()
{
    if (this->spiType == SPI4)
    {
        __HAL_RCC_SPI4_FORCE_RESET();
        __HAL_RCC_SPI4_RELEASE_RESET();
    }
    else if (this->spiType == SPI3)
    {
        __HAL_RCC_SPI3_FORCE_RESET();
        __HAL_RCC_SPI3_RELEASE_RESET();
    }
    else
    {
        __HAL_RCC_SPI1_FORCE_RESET();
        __HAL_RCC_SPI1_RELEASE_RESET();
    }
}


// Start the SPI and both DMA streams over at byte 0, register level (a few us). Run at every frame
// end while the bus is idle: whatever state the reply side was left in (a byte in the TX FIFO too
// many or too few, a stray clock edge in the bit counter) is gone before the next frame, in both
// directions. The DMA streams keep their HAL set up (addresses, circular, DMAMUX request).
void RemoraComms::rearm()
{
    RX_STREAM->CR &= ~DMA_SxCR_EN;
    TX_STREAM->CR &= ~DMA_SxCR_EN;
    while ((RX_STREAM->CR & DMA_SxCR_EN) || (TX_STREAM->CR & DMA_SxCR_EN)) {}

    // snapshot ptrTxData with byte-63 CRC-8 while TX DMA is stopped
    RemoraLink::prepareTxFrame(this->ptrTxData, &this->spiTxBuffer);

    // the only way to empty the TX FIFO: reset the peripheral, then its configuration as
    // HAL_SPI_Init left it (CFG1 / CFG2 take writes only while SPE is 0)
    this->resetSpi();
    this->spiType->CFG1 = this->cfg1;
    this->spiType->CFG2 = this->cfg2;
    this->spiType->CR2 = 0;                       // TSIZE 0: endless, the circular DMA

    DMA1->LIFCR = STREAMS_CLEAR;
    RX_STREAM->NDTR = SPI_BUFF_SIZE;
    TX_STREAM->NDTR = SPI_BUFF_SIZE;

    // RM0468 SPI DMA sequence: RXDMAEN, both streams, TXDMAEN, then SPE - the FIFO holds the first
    // reply bytes before the master's next clock edge
    this->spiType->CFG1 = this->cfg1 | SPI_CFG1_RXDMAEN;
    RX_STREAM->CR |= DMA_SxCR_EN;
    TX_STREAM->CR |= DMA_SxCR_EN;
    this->spiType->CFG1 = this->cfg1 | SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN;
    this->spiType->CR1 |= SPI_CR1_SPE;
}


void RemoraComms::stop()
{
    // the SD card has its own SPI bus here, pausing just keeps the frames in step with the main loop
    HAL_SPI_DMAStop(&this->spiHandle);
}


void RemoraComms::restart()
{
    HAL_SPI_DMAStop(&this->spiHandle);

    // wait for the master to finish any transfer in progress so the next frame starts on a boundary
    uint32_t start = HAL_GetTick();
    while (!this->slaveSelect.read() && (HAL_GetTick() - start) < 10) {}

    // reset the SPI peripheral to empty its FIFOs and clear the overrun flag
    this->resetSpi();

    // set SPI and DMA up again without resetting the TX buffer header like start() does
    this->init();
    this->startTransfer();
}
