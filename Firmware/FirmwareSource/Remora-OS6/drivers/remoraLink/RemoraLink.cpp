#include "RemoraLink.h"

// CRC-8/SMBUS lookup table (poly 0x07, init 0x00, no reflect, xorout 0x00)
static const uint8_t crc8Table[256] = {
    0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15, 0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65, 0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
    0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5, 0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
    0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85, 0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
    0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2, 0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
    0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2, 0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
    0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32, 0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
    0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42, 0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
    0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C, 0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
    0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC, 0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
    0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C, 0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
    0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C, 0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
    0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B, 0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
    0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B, 0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
    0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB, 0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
    0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB, 0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3
};

uint8_t remoraCrc8(const uint8_t* data, uint32_t len)
{
    uint8_t crc = 0x00;
    for (uint32_t i = 0; i < len; i++)
    {
        crc = crc8Table[crc ^ data[i]];
    }
    return crc;
}

static uint32_t txOverrideBuf[SPI_BUFF_SIZE / 4];
static volatile bool txOverrideActive = false;

void RemoraLink::setTxOverride(const uint8_t* frame)
{
#if defined(__ARM_ARCH)
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
#endif
    uint8_t* dst = (uint8_t*)txOverrideBuf;
    for (int i = 0; i < SPI_BUFF_SIZE; i++)
    {
        dst[i] = frame[i];
    }
    txOverrideActive = true;
#if defined(__ARM_ARCH)
    __asm__ volatile("msr primask, %0" :: "r"(primask) : "memory");
#endif
}

void RemoraLink::clearTxOverride(void)
{
    txOverrideActive = false;
}

void RemoraLink::prepareTxFrame(const volatile txData_t* src, txData_t* dst)
{
    uint32_t* d = (uint32_t*)dst->txBuffer;
    if (txOverrideActive)
    {
        for (int i = 0; i < SPI_BUFF_SIZE / 4; i++)
        {
            d[i] = txOverrideBuf[i];
        }
        // one-shot: once this reply is armed into spiTxBuffer and clocked out by the host's
        // POLL, the next rearm() immediately restores PRU_DATA so LinuxCNC never sees a
        // leftover PRU_UPLOAD (0x75706c64) frame on startup
        txOverrideActive = false;
        return;
    }

    const volatile uint32_t* s = (const volatile uint32_t*)src->txBuffer;
    for (int i = 0; i < SPI_BUFF_SIZE / 4; i++)
    {
        d[i] = s[i];
    }

    if (dst->header != PRU_UPLOAD)
    {
        dst->txBuffer[SPI_BUFF_SIZE - 2] = 0;
        dst->txBuffer[SPI_BUFF_SIZE - 1] = remoraCrc8(dst->txBuffer, SPI_BUFF_SIZE - 1);
    }
}

RemoraLink::RemoraLink(LinkHardware& hw, volatile rxData_t* ptrRxData, const volatile uint8_t* dmaRxBuffer) :
    hw(hw),
    ptrRxData(ptrRxData),
    dmaRxBuffer(dmaRxBuffer),
    qHead(0),
    qTail(0),
    lastEdgeTick(0),
    rearmed(true),
    restarting(false),
    tornCnt(0),
    rejectCnt(0),
    noDataCount(0),
    data(false),
    status(false),
    dataError(false),
    uploadFrame(false),
    dbgFrames(0), dbgReads(0), dbgWrites(0), dbgRejects(0), dbgCrcErrors(0), dbgTimeouts(0), dbgLastBad(0),
    dbgRearms(0), dbgLost(0), dbgLate(0), dbgTorn(0)
{
}


void RemoraLink::frameEnd()
{
    // NSS / CS has gone high, a frame is complete. The frame is copied here, not in the main loop:
    // the host may start the next frame right away and the circular DMA then overwrites the
    // buffer while the main loop is still reading it.

    this->lastEdgeTick = this->hw.millis();
    this->rearmed = false;

    // stop() / restart(): the DMA buffer is not a frame, and the SPI is the main loop's
    if (this->restarting) return;

    // the last byte may still be on its way from the SPI FIFO to memory, give the DMA a moment
    uint32_t remaining = this->hw.dmaRemaining();
    for (int i = 0; i < DMA_SETTLE_READS && remaining != SPI_BUFF_SIZE; i++)
    {
        remaining = this->hw.dmaRemaining();
    }

    // the frame out of the DMA buffer, which the next transfer rewrites
    const volatile uint32_t* src = (const volatile uint32_t*)this->dmaRxBuffer;
    uint32_t* frame = (uint32_t*)this->isrFrame.rxBuffer;
    bool torn = (remaining != SPI_BUFF_SIZE);
    if (!torn)
    {
        for (int i = 0; i < SPI_BUFF_SIZE / 4; i++)
        {
            frame[i] = src[i];
        }
        // the next frame started during the copy: the copy may hold bytes of both frames
        torn = (this->hw.dmaRemaining() != SPI_BUFF_SIZE);
    }

    // LinuxCNC's commands go to the threads right here, in the interrupt, not through the main
    // loop: with the CPU busy (step interrupts at a high step rate) the main loop is the first
    // to wait, and the step generator then ran on with the frequency of tens of ms ago (it did
    // not slow down with LinuxCNC: a following error, and the enable arrived late too). The
    // interrupt is above the threads, they see the 16 words change at once.
    bool badCrc = false;
    if (!torn)
    {
        if (this->isrFrame.header == PRU_WRITE || this->isrFrame.header == PRU_READ)
        {
            if (remoraCrc8(this->isrFrame.rxBuffer, SPI_BUFF_SIZE - 1) != this->isrFrame.rxBuffer[SPI_BUFF_SIZE - 1])
            {
                badCrc = true;
            }
            else if (this->isrFrame.header == PRU_WRITE)
            {
                txOverrideActive = false;
                volatile uint32_t* dst = (volatile uint32_t*)this->ptrRxData->rxBuffer;
                for (int i = 0; i < SPI_BUFF_SIZE / 4; i++)
                {
                    dst[i] = frame[i];
                }
                this->data = true;
            }
            else
            {
                txOverrideActive = false;
                this->data = true;
            }
        }
    }

    // the queue is for the main loop's part: statistics, bad headers and re-aligning, SD upload
    uint8_t slot = this->qHead;
    uint8_t next = (uint8_t)((slot + 1) % FRAME_QUEUE);
    if (next == this->qTail)
    {
        // the main loop is far behind: its copy of this frame is dropped, the ones queued stay intact
        this->dbgLost++;
    }
    else
    {
        if (!torn)
        {
            uint32_t* dst = (uint32_t*)this->frameQueue[slot].rxBuffer;
            for (int i = 0; i < SPI_BUFF_SIZE / 4; i++)
            {
                dst[i] = frame[i];
            }
        }
        this->frameTorn[slot] = torn;
        this->frameBadCrc[slot] = badCrc;
        this->qHead = next;                 // publish the slot after it is complete
    }

    // re-arm for the next frame, unless it has already started (NSS low again): then the circular
    // DMA simply carries on, as without the re-arm
    if (this->hw.nssHigh()) this->hw.rearm();
    else this->dbgLate++;
}


void RemoraLink::realign()
{
    this->restarting = true;
    this->hw.restart();
    this->qTail = this->qHead;              // frames queued before the re-align are stale
    this->rearmed = true;
    this->restarting = false;
}


void RemoraLink::tasks()
{
    // The reply (TX) side can lose its byte alignment without the receive side noticing: the
    // host then reads a header shifted by a byte or a few bits (00646174, bcbcbcbc, ...), drops
    // SPI-status and stops clocking, and every E-stop reset would meet the same shifted reply.
    // Whenever the bus has been quiet for IDLE_REARM_MS the SPI (bit counter, FIFOs) and both
    // DMA channels start over from byte 0, so the next frame is aligned in both directions.
    // LinuxCNC clocks every servo period (1 ms), this never runs while the link is up.
    if (this->qTail == this->qHead && !this->rearmed && (this->hw.millis() - this->lastEdgeTick) > IDLE_REARM_MS)
    {
        this->dbgRearms++;
        this->realign();
    }

    while (this->qTail != this->qHead)
    {
        // the interrupt never writes a queued slot, it drops a frame when the queue is full
        uint8_t slot = this->qTail;
        bool torn = this->frameTorn[slot];
        bool badCrc = this->frameBadCrc[slot];
        const rxData_t& frame = this->frameQueue[slot];

        this->dbgFrames++;

        if (torn)
        {
            // the NSS edge came in the middle of a DMA frame: once in a while a higher priority
            // interrupt was late, the frame is dropped. Edge after edge means the DMA lost the
            // frame boundary (started mid frame at boot, a byte missing), every following frame
            // would be shifted: re-align. No printf here, it blocks the main loop
            this->qTail = (uint8_t)((slot + 1) % FRAME_QUEUE);
            this->dbgTorn++;
            if (++this->tornCnt >= EDGE_REALIGN)
            {
                this->tornCnt = 0;
                this->dbgTimeouts++;
                this->realign();
            }
            continue;
        }
        this->tornCnt = 0;

        if (badCrc)
        {
            this->rejectCnt++;
            this->dbgCrcErrors++;
            this->dbgRejects++;
            this->dbgLastBad = frame.header;
            if (this->rejectCnt > 5)
            {
                this->dataError = true;
            }
            if (this->rejectCnt >= REJECT_REALIGN)
            {
                this->rejectCnt = 0;
                this->realign();
            }
        }
        else
        {
            switch (frame.header)
            {
                case PRU_READ:
                    this->dbgReads++;
                    this->rejectCnt = 0;
                    break;

                case PRU_WRITE:
                    // the data went to rxData in the interrupt (frameEnd)
                    this->dbgWrites++;
                    this->rejectCnt = 0;
                    break;

                case PRU_UPLOAD:
                    this->rejectCnt = 0;
                    for (int i = 0; i < SPI_BUFF_SIZE; i++)
                    {
                        this->uploadRxBuffer.rxBuffer[i] = frame.rxBuffer[i];
                    }
                    this->uploadFrame = true;
                    break;

                default:
                    this->rejectCnt++;
                    this->dbgRejects++;
                    this->dbgLastBad = frame.header;
                    if (this->rejectCnt > 5)
                    {
                        this->dataError = true;
                    }
                    // a shifted DMA rejects every frame, a single bad header is harmless: re-align only
                    // when they persist. A re-align in the middle of traffic costs the host a bad reply
                    if (this->rejectCnt >= REJECT_REALIGN)
                    {
                        this->rejectCnt = 0;
                        this->realign();
                    }
            }
        }

        // the slot is free only now: the interrupt may fill it while the frame is read above
        if (this->qTail == slot) this->qTail = (uint8_t)((slot + 1) % FRAME_QUEUE);
    }
}


void RemoraLink::servoUpdate()
{
    if (this->data)
    {
        this->noDataCount = 0;
        this->status = true;
    }
    else
    {
        this->noDataCount++;
    }

    if (this->noDataCount > DATA_ERR_MAX)
    {
        this->noDataCount = 0;
        this->status = false;
    }

    this->data = false;
}


bool RemoraLink::getUploadFrame(uint8_t* frame)
{
    if (!this->uploadFrame) return false;

    for (int i = 0; i < SPI_BUFF_SIZE; i++)
    {
        frame[i] = this->uploadRxBuffer.rxBuffer[i];
    }
    this->uploadFrame = false;
    return true;
}


void RemoraLink::stopLink()
{
    // restartLink() resumes; until then the NSS interrupt must not touch the SPI
    this->restarting = true;
    this->hw.stop();
}


void RemoraLink::restartLink()
{
    this->realign();
}
