#include "mbed.h"
#include "configuration.h"

#ifdef REMORA_HAS_NODE_UART

#include "drivers/nodeUart/nodeUart.h"
#include "hal/serial_api.h"
#include "hal/pinmap.h"
#include "PeripheralPins.h"

/***********************************************************************
    STM32G0: USART4 with DMA1 channel 1 (receive, circular) and channel 2
    (transmit). USART4 is one of the G0B1's USARTs without a FIFO. The LED
    chains (drivers/ws2812) are on DMA2.

    The receive ring holds 20 ms at 250000 baud; the main loop comes by
    far more often. If it ever falls behind, the frame CRC catches it.
************************************************************************/

#define RING    512u                        // both rings, a power of 2

#define RX_DMA  DMA1_Channel1               // DMAMUX channel 0
#define TX_DMA  DMA1_Channel2               // DMAMUX channel 1

static serial_t uart;
static volatile uint8_t rxRing[RING];
static uint32_t rxTail = 0;
static volatile uint8_t txRing[RING];
static uint32_t txHead = 0;                 // next free
static uint32_t txTail = 0;                 // next to send, or being sent
static uint32_t txChunk = 0;                // bytes the DMA is sending, 0: idle


bool nodeUartStart(PinName tx, PinName rx, int baud)
{
    if (pinmap_peripheral(tx, PinMap_UART_TX) != (uint32_t)UART_4 ||
        pinmap_peripheral(rx, PinMap_UART_RX) != (uint32_t)UART_4) return false;

    serial_init(&uart, tx, rx);             // clock, pins; no interrupt is enabled
    serial_format(&uart, 8, ParityNone, 1);
    serial_baud(&uart, baud);

    __HAL_RCC_DMA1_CLK_ENABLE();            // also the clock of the DMAMUX
    DMAMUX1_Channel0->CCR = DMA_REQUEST_USART4_RX;
    DMAMUX1_Channel1->CCR = DMA_REQUEST_USART4_TX;

    RX_DMA->CCR = 0;
    RX_DMA->CPAR = (uint32_t)&USART4->RDR;
    RX_DMA->CMAR = (uint32_t)rxRing;
    RX_DMA->CNDTR = RING;
    RX_DMA->CCR = DMA_CCR_PL | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;

    TX_DMA->CCR = 0;
    TX_DMA->CPAR = (uint32_t)&USART4->TDR;

    // OVRDIS, only writable while the USART is off: a byte from before the DMA ran cannot block it
    USART4->CR1 &= ~USART_CR1_UE;
    USART4->CR3 |= USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_OVRDIS;
    USART4->CR1 |= USART_CR1_UE;
    return true;
}


bool nodeUartRead(uint8_t* byte)
{
    uint32_t head = (RING - RX_DMA->CNDTR) & (RING - 1u);       // CNDTR counts down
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
        if (TX_DMA->CNDTR) return;
        txTail = (txTail + txChunk) & (RING - 1u);
        txChunk = 0;
    }
    if (txHead == txTail) return;

    txChunk = (txHead > txTail ? txHead : RING) - txTail;       // up to the end of the ring
    TX_DMA->CCR = 0;                                            // CNDTR is only writable while it is off
    TX_DMA->CMAR = (uint32_t)&txRing[txTail];
    TX_DMA->CNDTR = txChunk;
    __DMB();
    TX_DMA->CCR = DMA_CCR_PL_0 | DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

#endif
