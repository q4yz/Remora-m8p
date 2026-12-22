#include "mbed.h"
#include "configuration.h"

#ifdef REMORA_HAS_NODE_UART

#include "drivers/nodeUart/nodeUart.h"
#include "hal/serial_api.h"
#include "hal/pinmap.h"
#include "PeripheralPins.h"

/***********************************************************************
    STM32F1: USART1 with DMA1 channel 5 (receive, circular) and channel 4
    (transmit). The F1 USART has a single data register and no FIFO.

    The receive ring holds 20 ms at 250000 baud; the main loop comes by
    far more often. If it ever falls behind, the frame CRC catches it.
************************************************************************/

#define RING    512u                        // both rings, a power of 2

#define RX_DMA  DMA1_Channel5
#define TX_DMA  DMA1_Channel4

static serial_t uart;
static volatile uint8_t rxRing[RING];
static uint32_t rxTail = 0;
static volatile uint8_t txRing[RING];
static uint32_t txHead = 0;                 // next free
static uint32_t txTail = 0;                 // next to send, or being sent
static uint32_t txChunk = 0;                // bytes the DMA is sending, 0: idle


bool nodeUartStart(PinName tx, PinName rx, int baud)
{
    if (pinmap_peripheral(tx, PinMap_UART_TX) != (uint32_t)UART_1 ||
        pinmap_peripheral(rx, PinMap_UART_RX) != (uint32_t)UART_1) return false;

    serial_init(&uart, tx, rx);             // clock, pins; no interrupt is enabled
    serial_format(&uart, 8, ParityNone, 1);
    serial_baud(&uart, baud);

    __HAL_RCC_DMA1_CLK_ENABLE();
    RX_DMA->CCR = 0;
    RX_DMA->CPAR = (uint32_t)&USART1->DR;
    RX_DMA->CMAR = (uint32_t)rxRing;
    RX_DMA->CNDTR = RING;
    RX_DMA->CCR = DMA_CCR_PL | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;

    TX_DMA->CCR = 0;
    TX_DMA->CPAR = (uint32_t)&USART1->DR;

    USART1->CR3 |= USART_CR3_DMAR | USART_CR3_DMAT;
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
