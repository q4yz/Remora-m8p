#include "RemoraCAN.h"
#include "configuration.h"                  // board.h: BOARD_CAN

#define CAN_KERNEL_CLOCK    HSE_VALUE       // 25 MHz on the boards of this family
#define CAN_TQ_PER_BIT      25u             // 1 sync + 21 seg1 + 3 seg2: sample point 88 %
#define CAN_TX_FIFO         8u              // TX FIFO elements

// the board's controller: board.h, BOARD_CAN = instance, port, RX pin, TX pin, alternate function
CanBus* canBusCreate(uint32_t bitrate)
{
#ifdef BOARD_CAN
    return new RemoraCAN(BOARD_CAN, bitrate);
#else
    (void)bitrate;
    return nullptr;
#endif
}


RemoraCAN::RemoraCAN(FDCAN_GlobalTypeDef* instance, GPIO_TypeDef* port, uint16_t rxPin, uint16_t txPin,
                     uint8_t alternate, uint32_t bitrate) :
    bitrate(bitrate),
    running(false),
    busOffCount(0),
    txCount(0),
    txDropped(0),
    rxCount(0),
    lastError(0)
{
    // FDCAN kernel clock from the crystal (HSE), FDCAN1 and FDCAN2 share the clock enable
    RCC_PeriphCLKInitTypeDef clk = {0};
    clk.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    clk.FdcanClockSelection = RCC_FDCANCLKSOURCE_HSE;
    HAL_RCCEx_PeriphCLKConfig(&clk);
    __HAL_RCC_FDCAN_CLK_ENABLE();

    if (port == GPIOA) __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB) __HAL_RCC_GPIOB_CLK_ENABLE();
    else if (port == GPIOC) __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOD) __HAL_RCC_GPIOD_CLK_ENABLE();
    else if (port == GPIOE) __HAL_RCC_GPIOE_CLK_ENABLE();
    else if (port == GPIOH) __HAL_RCC_GPIOH_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = (1u << rxPin) | (1u << txPin);
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = alternate;
    HAL_GPIO_Init(port, &gpio);

    memset(&this->hfdcan, 0, sizeof(this->hfdcan));
    this->hfdcan.Instance = instance;
    this->hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    this->hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    this->hfdcan.Init.AutoRetransmission = ENABLE;
    this->hfdcan.Init.TransmitPause = DISABLE;
    this->hfdcan.Init.ProtocolException = DISABLE;
    this->hfdcan.Init.NominalPrescaler = (bitrate > 0) ? (CAN_KERNEL_CLOCK / (CAN_TQ_PER_BIT * bitrate)) : 0;
    this->hfdcan.Init.NominalSyncJumpWidth = 3;
    this->hfdcan.Init.NominalTimeSeg1 = 21;
    this->hfdcan.Init.NominalTimeSeg2 = 3;
    this->hfdcan.Init.DataPrescaler = this->hfdcan.Init.NominalPrescaler;      // unused, classic CAN
    this->hfdcan.Init.DataSyncJumpWidth = 3;
    this->hfdcan.Init.DataTimeSeg1 = 21;
    this->hfdcan.Init.DataTimeSeg2 = 3;
    // message RAM: no filters (the global filter accepts everything), RX FIFO 0 and the TX FIFO
    this->hfdcan.Init.MessageRAMOffset = (instance == FDCAN1) ? 0 : 1280;
    this->hfdcan.Init.StdFiltersNbr = 0;
    this->hfdcan.Init.ExtFiltersNbr = 0;
    this->hfdcan.Init.RxFifo0ElmtsNbr = 32;
    this->hfdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    this->hfdcan.Init.RxFifo1ElmtsNbr = 0;
    this->hfdcan.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    this->hfdcan.Init.RxBuffersNbr = 0;
    this->hfdcan.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    this->hfdcan.Init.TxEventsNbr = 0;
    this->hfdcan.Init.TxBuffersNbr = 0;
    this->hfdcan.Init.TxFifoQueueElmtsNbr = CAN_TX_FIFO;
    this->hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    this->hfdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
}


bool RemoraCAN::start()
{
    if (this->bitrate == 0 || this->hfdcan.Init.NominalPrescaler == 0 ||
        CAN_KERNEL_CLOCK % (CAN_TQ_PER_BIT * this->bitrate) != 0)
    {
        printf("CAN: bit rate %lu not possible, use 1000000, 500000, 250000 or 125000\n", (unsigned long)this->bitrate);
        return false;
    }

    if (HAL_FDCAN_Init(&this->hfdcan) != HAL_OK)
    {
        printf("CAN: init failed\n");
        return false;
    }

    // no filters: every data frame into RX FIFO 0, remote frames rejected
    if (HAL_FDCAN_ConfigGlobalFilter(&this->hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&this->hfdcan) != HAL_OK)
    {
        printf("CAN: start failed\n");
        return false;
    }

    this->running = true;
    printf("CAN: running at %lu bit/s\n", (unsigned long)this->bitrate);
    return true;
}


bool RemoraCAN::send(const canFrame_t& frame)
{
    if (!this->running || frame.len > 8) return false;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&this->hfdcan) == 0)                   // never block
    {
        this->txDropped++;
        return false;
    }

    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = frame.id;
    header.IdType = frame.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = (uint32_t)frame.len << 16;      // FDCAN_DLC_BYTES_n for n <= 8
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0;

    if (HAL_FDCAN_AddMessageToTxFifoQ(&this->hfdcan, &header, (uint8_t*)frame.data) != HAL_OK) return false;
    this->txCount++;
    return true;
}


bool RemoraCAN::receive(canFrame_t& frame)
{
    if (!this->running) return false;
    if (HAL_FDCAN_GetRxFifoFillLevel(&this->hfdcan, FDCAN_RX_FIFO0) == 0) return false;

    FDCAN_RxHeaderTypeDef header;
    if (HAL_FDCAN_GetRxMessage(&this->hfdcan, FDCAN_RX_FIFO0, &header, frame.data) != HAL_OK) return false;

    frame.id = header.Identifier;
    frame.extended = (header.IdType == FDCAN_EXTENDED_ID);
    frame.len = (uint8_t)((header.DataLength >> 16) & 0xF);
    if (frame.len > 8) frame.len = 8;                   // classic CAN only
    this->rxCount++;
    return true;
}


void RemoraCAN::service()
{
    if (!this->running) return;

    // bus-off (e.g. bus unplugged, missing termination): the peripheral stops, restart it
    FDCAN_ProtocolStatusTypeDef status;
    if (HAL_FDCAN_GetProtocolStatus(&this->hfdcan, &status) != HAL_OK) return;

    // reading the status clears the last error code, keep the last real one for printStatus()
    if (status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE && status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
    {
        this->lastError = status.LastErrorCode;
    }

    if (status.BusOff)
    {
        this->busOffCount++;
        HAL_FDCAN_Stop(&this->hfdcan);
        HAL_FDCAN_Start(&this->hfdcan);
    }
}


uint16_t RemoraCAN::getErrorCount()
{
    FDCAN_ErrorCountersTypeDef counters;
    if (HAL_FDCAN_GetErrorCounters(&this->hfdcan, &counters) != HAL_OK) return 0xFFFF;
    return (uint16_t)(counters.TxErrorCnt + counters.RxErrorCnt);
}


void RemoraCAN::printStatus()
{
    static const char* const errorNames[8] = { "none", "stuff", "form", "ACK (nobody answers)",
                                               "bit1", "bit0", "CRC", "none" };

    FDCAN_ErrorCountersTypeDef counters = {0};
    HAL_FDCAN_GetErrorCounters(&this->hfdcan, &counters);

    printf("CAN: tx %lu (dropped %lu, waiting %lu), rx %lu, tx-errors %lu, rx-errors %lu%s, last error %s, bus-off %lu\n",
           (unsigned long)this->txCount, (unsigned long)this->txDropped,
           (unsigned long)(CAN_TX_FIFO - HAL_FDCAN_GetTxFifoFreeLevel(&this->hfdcan)),
           (unsigned long)this->rxCount,
           (unsigned long)counters.TxErrorCnt, (unsigned long)counters.RxErrorCnt,
           counters.RxErrorPassive ? " (passive)" : "",
           errorNames[this->lastError & 7], (unsigned long)this->busOffCount);
}
