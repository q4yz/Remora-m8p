#include "mbed.h"
#include "configuration.h"

#ifdef REMORA_HAS_NODE_UART

#include "drivers/nodeUart/nodeUart.h"
#include "hal/serial_api.h"
#include "hal/pinmap.h"
#include "PeripheralPins.h"

/***********************************************************************
    STM32F4: USART1 with DMA2 stream 2 (receive, circular) and stream 7
    (transmit), both channel 4. The F4 USART has a single data register
    and no FIFO. The LED chains (drivers/ws2812) use neither stream.

    The receive ring holds 20 ms at 250000 baud; the main loop comes by
    far more often. If it ever falls behind, the frame CRC catches it.
************************************************************************/

#define RING    512u                        // both rings, a power of 2

#define RX_DMA  DMA2_Stream2
#define TX_DMA  DMA2_Stream7
#define DMA_CH4 (4u << DMA_SxCR_CHSEL_Pos)
#define RX_FLAGS (DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2)
#define TX_FLAGS (DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7)

static serial_t uart;
static volatile uint8_t rxRing[RING];
static uint32_t rxTail = 0;
static volatile uint8_t txRing[RING];
static uint32_t txHead = 0;                 // next free
static uint32_t txTail = 0;                 // next to send, or being sent
static uint32_t txChunk = 0;                // bytes the DMA is sending, 0: idle


static void streamOff(DMA_Stream_TypeDef* s)
{
    s->CR = 0;
    for (int i = 0; i < 1000 && (s->CR & DMA_SxCR_EN); i++) {}
}


bool nodeUartStart(PinName tx, PinName rx, int baud)
{
    if (pinmap_peripheral(tx, PinMap_UART_TX) != (uint32_t)UART_1 ||
        pinmap_peripheral(rx, PinMap_UART_RX) != (uint32_t)UART_1) return false;

    serial_init(&uart, tx, rx);             // clock, pins; no interrupt is enabled
    serial_format(&uart, 8, ParityNone, 1);
    serial_baud(&uart, baud);

    __HAL_RCC_DMA2_CLK_ENABLE();
    streamOff(RX_DMA);
    DMA2->LIFCR = RX_FLAGS;
    RX_DMA->PAR = (uint32_t)&USART1->DR;
    RX_DMA->M0AR = (uint32_t)rxRing;
    RX_DMA->NDTR = RING;
    RX_DMA->FCR = 0;                        // direct mode, no FIFO
    RX_DMA->CR = DMA_CH4 | DMA_SxCR_PL | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    RX_DMA->CR |= DMA_SxCR_EN;

    streamOff(TX_DMA);
    TX_DMA->PAR = (uint32_t)&USART1->DR;
    TX_DMA->FCR = 0;

    USART1->CR3 |= USART_CR3_DMAR | USART_CR3_DMAT;
    return true;
}


bool nodeUartRead(uint8_t* byte)
{
    uint32_t head = (RING - RX_DMA->NDTR) & (RING - 1u);       // NDTR counts down
    if (head == rxTail) return false;
    __DMB();
    *byte = rxRing[rxTail];
    rxTail = (rxTail + 1u) & (RING - 1u);
    return true;
}


bool nodeUartWrite(const uint8_t* data, size_t len)
{
    uint32_t used = (txHead - txTail) & (RING - 1u);
    if (len > RING - 1u - used) return false;
    for (size_t i = 0; i < len; i++)
    {
        txRing[txHead] = data[i];
        txHead = (txHead + 1u) & (RING - 1u);
    }
    nodeUartService();
    return true;
}


void nodeUartService(void)
{
    if (txChunk)
    {
        if (TX_DMA->CR & DMA_SxCR_EN) return;                   // the stream switches itself off at the end
        txTail = (txTail + txChunk) & (RING - 1u);
        txChunk = 0;
    }
    if (txHead == txTail) return;

    txChunk = (txHead > txTail ? txHead : RING) - txTail;       // up to the end of the ring
    DMA2->HIFCR = TX_FLAGS;                                     // a stream does not start with old flags
    TX_DMA->M0AR = (uint32_t)&txRing[txTail];
    TX_DMA->NDTR = txChunk;
    TX_DMA->CR = DMA_CH4 | DMA_SxCR_PL_0 | DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    __DMB();
    TX_DMA->CR |= DMA_SxCR_EN;
}

#endif
