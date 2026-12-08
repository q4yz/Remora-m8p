// PC test of the SPI link logic (drivers/remoraLink/RemoraLink.cpp) against a simulated SPI / DMA
#include "RemoraLink.h"

#include <cstdio>
#include <cstring>
#include <deque>
#include <string>

volatile rxData_t rxData;
volatile txData_t txData;

static int fails;
#define CHECK(c) do { if (c) printf("  ok   %s\n", #c); else { printf("  FAIL %s\n", #c); fails++; } } while (0)

// the SPI / DMA / NSS side of one board
struct FakeHw : LinkHardware
{
    rxData_t dma;                       // RX DMA target
    uint32_t remaining = SPI_BUFF_SIZE; // DMA counter when no sequence is queued
    std::deque<uint32_t> counter;       // DMA counter values, one per read
    bool nss = true;
    uint32_t now = 0;
    int rearms = 0, restarts = 0, stops = 0;

    uint32_t dmaRemaining() override
    {
        if (counter.empty()) return remaining;
        uint32_t v = counter.front();
        counter.pop_front();
        return v;
    }
    bool nssHigh() override { return nss; }
    void rearm() override { rearms++; }
    void restart() override { restarts++; }
    void stop() override { stops++; }
    uint32_t millis() override { return now; }
};

struct Rig
{
    FakeHw hw;
    RemoraLink link;
    Rig() : link(hw, &rxData, hw.dma.rxBuffer) { memset((void*)&rxData, 0, sizeof(rxData)); }

    // fill hw.dma with a frame and stamp CRC-8 (unless PRU_UPLOAD, which uses CRC-32)
    void prepareFrame(int32_t header, int32_t cmd0 = 0)
    {
        memset(hw.dma.rxBuffer, 0xA5, SPI_BUFF_SIZE);
        hw.dma.header = header;
        hw.dma.jointFreqCmd[0] = cmd0;
        if (header != PRU_UPLOAD)
        {
            hw.dma.rxBuffer[SPI_BUFF_SIZE - 1] = remoraCrc8(hw.dma.rxBuffer, SPI_BUFF_SIZE - 1);
        }
    }

    // the host clocks one complete frame, NSS goes high
    void frame(int32_t header, int32_t cmd0 = 0)
    {
        prepareFrame(header, cmd0);
        link.frameEnd();
    }
};

static void writeFrame()
{
    Rig r;
    r.frame(PRU_WRITE, 1234);
    CHECK(rxData.jointFreqCmd[0] == 1234);            // at the frame end, without the main loop
    r.link.servoUpdate();
    CHECK(r.link.getStatus());                        // the link status too
    r.link.tasks();
    CHECK(rxData.header == PRU_WRITE);
    CHECK(r.link.dbgWrites == 1 && r.link.dbgFrames == 1);
    CHECK(r.hw.rearms == 1);                          // re-armed at the frame end, bus idle
    r.link.servoUpdate();
    CHECK(r.link.getStatus());
}

static void readFrame()
{
    Rig r;
    r.frame(PRU_READ, 99);
    r.link.tasks();
    CHECK(r.link.dbgReads == 1);
    CHECK(rxData.jointFreqCmd[0] == 0);              // READ data is not used
    r.link.servoUpdate();
    CHECK(r.link.getStatus());
}

static void tornFrames()
{
    Rig r;
    r.hw.remaining = 10;                              // NSS edge in the middle of a DMA frame
    r.frame(PRU_WRITE, 1);
    r.frame(PRU_WRITE, 2);
    r.link.tasks();
    CHECK(r.link.dbgTorn == 2 && r.link.dbgWrites == 0);
    CHECK(r.hw.restarts == 0);
    r.frame(PRU_WRITE, 3);
    r.link.tasks();
    CHECK(r.link.dbgTorn == 3);
    CHECK(r.hw.restarts == 1 && r.link.dbgTimeouts == 1);   // EDGE_REALIGN torn frames in a row
    CHECK(rxData.jointFreqCmd[0] == 0);

    r.hw.remaining = SPI_BUFF_SIZE;                   // aligned again
    r.frame(PRU_WRITE, 4);
    r.link.tasks();
    CHECK(rxData.jointFreqCmd[0] == 4);
}

static void tornCountResetsOnGoodFrame()
{
    Rig r;
    r.hw.remaining = 10;
    r.frame(PRU_WRITE); r.frame(PRU_WRITE);
    r.link.tasks();
    r.hw.remaining = SPI_BUFF_SIZE;
    r.frame(PRU_WRITE);
    r.link.tasks();
    r.hw.remaining = 10;
    r.frame(PRU_WRITE); r.frame(PRU_WRITE);
    r.link.tasks();
    CHECK(r.link.dbgTorn == 4);
    CHECK(r.hw.restarts == 0);                        // never 3 in a row
}

static void nextFrameDuringCopy()
{
    Rig r;
    r.hw.counter = {SPI_BUFF_SIZE, 60};               // complete at the edge, the next frame started during the copy
    r.frame(PRU_WRITE, 7);
    r.link.tasks();
    CHECK(r.link.dbgTorn == 1 && r.link.dbgWrites == 0);
}

static void dmaSettles()
{
    Rig r;
    r.hw.counter = {1, 1, SPI_BUFF_SIZE};             // the last byte reaches memory a moment after the edge
    r.frame(PRU_WRITE, 8);
    r.link.tasks();
    CHECK(r.link.dbgTorn == 0);
    CHECK(rxData.jointFreqCmd[0] == 8);
}

static void queueFull()
{
    Rig r;
    for (int i = 1; i <= FRAME_QUEUE; i++) r.frame(PRU_WRITE, i);
    CHECK(r.link.dbgLost == 1);                       // FRAME_QUEUE - 1 slots
    CHECK(r.hw.rearms == FRAME_QUEUE);                // the dropped frame re-arms too
    r.link.tasks();
    CHECK(r.link.dbgWrites == FRAME_QUEUE - 1);
    CHECK(rxData.jointFreqCmd[0] == FRAME_QUEUE);     // the data of the frame the main loop lost was used
}

// the main loop does not run at all (the CPU is busy): LinuxCNC's commands still arrive
static void mainLoopStarved()
{
    Rig r;
    for (int i = 1; i <= 50; i++)
    {
        r.frame(PRU_WRITE, i * 100);
        r.link.servoUpdate();
    }
    CHECK(rxData.jointFreqCmd[0] == 5000);
    CHECK(r.link.getStatus());
    CHECK(r.link.dbgLost == 50 - (FRAME_QUEUE - 1));
    r.hw.remaining = 10;                              // a torn frame never reaches rxData
    r.frame(PRU_WRITE, 7);
    CHECK(rxData.jointFreqCmd[0] == 5000);
}

static void lateFrameEnd()
{
    Rig r;
    r.hw.nss = false;                                 // the next frame already started when the interrupt ran
    r.frame(PRU_WRITE, 5);
    CHECK(r.link.dbgLate == 1);
    CHECK(r.hw.rearms == 0);                          // no re-arm in the middle of a frame
    r.link.tasks();
    CHECK(rxData.jointFreqCmd[0] == 5);               // the frame itself is fine
}

static void badHeaders()
{
    Rig r;
    for (int i = 0; i < 5; i++) { r.frame(0x00646174); r.link.tasks(); }
    CHECK(!r.link.getError());
    r.frame(0x00646174);
    r.link.tasks();
    CHECK(r.link.getError());                         // more than 5
    CHECK(r.link.dbgLastBad == 0x00646174);
    for (int i = 0; i < REJECT_REALIGN - 6; i++) { r.frame(0x00646174); r.link.tasks(); }
    CHECK(r.hw.restarts == 1);                        // REJECT_REALIGN bad headers in a row
    for (int i = 0; i < REJECT_REALIGN - 1; i++) { r.frame(0xbcbcbcbc); r.link.tasks(); }
    CHECK(r.hw.restarts == 1);                        // counted from 0 again after the re-align
    r.frame(0xbcbcbcbc); r.link.tasks();
    CHECK(r.hw.restarts == 2);
    CHECK(r.link.dbgRejects == 2 * REJECT_REALIGN);
}

static void goodFrameResetsRejects()
{
    Rig r;
    for (int i = 0; i < REJECT_REALIGN - 1; i++) { r.frame(0x07070707); r.link.tasks(); }
    r.frame(PRU_READ); r.link.tasks();
    for (int i = 0; i < REJECT_REALIGN - 1; i++) { r.frame(0x07070707); r.link.tasks(); }
    CHECK(r.hw.restarts == 0);                        // isolated bad headers never re-align
}

static void idleRearm()
{
    Rig r;
    r.frame(PRU_WRITE);
    r.link.tasks();
    r.hw.now = IDLE_REARM_MS;
    r.link.tasks();
    CHECK(r.hw.restarts == 0);                        // not yet
    r.hw.now = IDLE_REARM_MS + 1;
    r.link.tasks();
    CHECK(r.hw.restarts == 1 && r.link.dbgRearms == 1);
    r.hw.now = 1000;
    r.link.tasks();
    CHECK(r.hw.restarts == 1);                        // once per quiet period
    r.frame(PRU_WRITE);
    r.link.tasks();
    r.hw.now = 1000 + IDLE_REARM_MS + 1;
    r.link.tasks();
    CHECK(r.hw.restarts == 2);                        // the next quiet period
}

static void noIdleRearmAtBoot()
{
    Rig r;
    r.hw.now = 5000;                                  // no frame since boot: already armed by start()
    r.link.tasks();
    CHECK(r.hw.restarts == 0);
}

static void linkStatus()
{
    Rig r;
    r.frame(PRU_WRITE); r.link.tasks();
    r.link.servoUpdate();
    CHECK(r.link.getStatus());
    for (int i = 0; i < DATA_ERR_MAX; i++) r.link.servoUpdate();
    CHECK(r.link.getStatus());                        // DATA_ERR_MAX periods without data are tolerated
    r.link.servoUpdate();
    CHECK(!r.link.getStatus());
    r.frame(PRU_READ); r.link.tasks();
    r.link.servoUpdate();
    CHECK(r.link.getStatus());                        // back with the next good frame
}

static void stopAndRestart()
{
    Rig r;
    r.link.stopLink();
    CHECK(r.hw.stops == 1);
    r.frame(PRU_WRITE, 11);                           // the DMA is stopped, the buffer is not a frame
    CHECK(r.hw.rearms == 0);
    r.link.tasks();
    CHECK(r.link.dbgFrames == 0 && rxData.jointFreqCmd[0] == 0);
    r.link.restartLink();
    CHECK(r.hw.restarts == 1);
    r.frame(PRU_WRITE, 12);
    r.link.tasks();
    CHECK(rxData.jointFreqCmd[0] == 12 && r.hw.rearms == 1);
}

static void realignDropsStaleFrames()
{
    Rig r;
    r.hw.remaining = 10;
    r.frame(PRU_WRITE); r.frame(PRU_WRITE); r.frame(PRU_WRITE);
    r.link.tasks();                                   // the third re-aligns
    CHECK(r.hw.restarts == 1);
    r.hw.remaining = SPI_BUFF_SIZE;
    r.frame(PRU_WRITE, 21);
    r.link.tasks();
    CHECK(r.link.dbgFrames == 4);
    CHECK(rxData.jointFreqCmd[0] == 21);
}

static void uploadFrame()
{
    Rig r;
    uint8_t buf[SPI_BUFF_SIZE];
    CHECK(!r.link.getUploadFrame(buf));
    r.frame(PRU_UPLOAD, 0x11223344);
    r.link.tasks();
    CHECK(r.link.getUploadFrame(buf));
    int32_t header, cmd;
    memcpy(&header, buf, 4);
    memcpy(&cmd, buf + 4, 4);
    CHECK(header == PRU_UPLOAD && cmd == 0x11223344);
    CHECK(!r.link.getUploadFrame(buf));               // taken once
    CHECK(rxData.header == 0);                        // never reaches rxData
}

static uint8_t refCrc8(const uint8_t* data, uint32_t len)
{
    uint8_t crc = 0x00;
    for (uint32_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static void crcVectors()
{
    const uint8_t check[] = {'1','2','3','4','5','6','7','8','9'};
    CHECK(remoraCrc8(check, 9) == 0xF4);

    uint8_t zeros[SPI_BUFF_SIZE - 1];
    memset(zeros, 0x00, sizeof(zeros));
    CHECK(remoraCrc8(zeros, sizeof(zeros)) == 0x00);

    const uint8_t one[1] = {0x01};
    CHECK(remoraCrc8(one, 1) == 0x07);

    // verify LUT matches bitwise CRC-8/SMBUS for all 256 single-byte inputs
    bool allMatch = true;
    for (int v = 0; v < 256; v++)
    {
        uint8_t b = (uint8_t)v;
        if (remoraCrc8(&b, 1) != refCrc8(&b, 1)) allMatch = false;
    }
    CHECK(allMatch);

    // verify flipping any single bit in a 63-byte all-0xFF payload changes the CRC
    uint8_t ones[SPI_BUFF_SIZE - 1];
    memset(ones, 0xFF, sizeof(ones));
    uint8_t baseCrc = remoraCrc8(ones, sizeof(ones));
    CHECK(baseCrc == refCrc8(ones, sizeof(ones)));
    bool allFlipped = true;
    for (uint32_t i = 0; i < sizeof(ones); i++)
    {
        ones[i] ^= 0x01;
        if (remoraCrc8(ones, sizeof(ones)) == baseCrc) allFlipped = false;
        ones[i] ^= 0x01;
    }
    CHECK(allFlipped);
}

static void crcWriteBitflips()
{
    Rig r;
    // establish known valid state in rxData
    r.prepareFrame(PRU_WRITE, 1234);
    r.hw.dma.setPoint[0] = 200.0f;
    r.hw.dma.jointEnable = 0x05;
    r.hw.dma.outputs = 0x1234;
    r.hw.dma.rxBuffer[SPI_BUFF_SIZE - 1] = remoraCrc8(r.hw.dma.rxBuffer, SPI_BUFF_SIZE - 1);
    r.link.frameEnd();
    r.link.tasks();
    CHECK(rxData.jointFreqCmd[0] == 1234);
    CHECK(rxData.jointEnable == 0x05);
    CHECK(r.link.dbgWrites == 1 && r.link.dbgCrcErrors == 0);

    // flip 1 bit in each non-header field + CRC byte: rxData must stay completely untouched
    const int offsets[] = {4, 35, 36, 59, 60, 61, 62, 63};
    int expectedCrcErr = 0;
    for (int off : offsets)
    {
        r.prepareFrame(PRU_WRITE, 99999);
        r.hw.dma.setPoint[0] = 999.0f;
        r.hw.dma.jointEnable = 0xFF;
        r.hw.dma.outputs = 0xBEEF;
        r.hw.dma.rxBuffer[SPI_BUFF_SIZE - 1] = remoraCrc8(r.hw.dma.rxBuffer, SPI_BUFF_SIZE - 1);
        r.hw.dma.rxBuffer[off] ^= 0x04;
        r.link.frameEnd();
        r.link.tasks();
        expectedCrcErr++;
    }
    CHECK(rxData.jointFreqCmd[0] == 1234);
    CHECK(rxData.setPoint[0] == 200.0f);
    CHECK(rxData.jointEnable == 0x05);
    CHECK(rxData.outputs == 0x1234);
    CHECK(r.link.dbgWrites == 1);
    CHECK(r.link.dbgCrcErrors == (uint32_t)expectedCrcErr);
    CHECK(r.link.dbgRejects == (uint32_t)expectedCrcErr);

    // ISR-level protection while main loop is starved (tasks() not called)
    Rig r2;
    r2.frame(PRU_WRITE, 4321);
    r2.link.servoUpdate();
    CHECK(rxData.jointFreqCmd[0] == 4321);
    CHECK(r2.link.getStatus());
    // drain link status down to false
    for (int i = 0; i <= DATA_ERR_MAX; i++) r2.link.servoUpdate();
    CHECK(!r2.link.getStatus());
    // send corrupted PRU_WRITE without calling tasks()
    r2.prepareFrame(PRU_WRITE, 77777);
    r2.hw.dma.rxBuffer[4] ^= 0x01;
    r2.link.frameEnd();
    CHECK(rxData.jointFreqCmd[0] == 4321);            // rejected in frameEnd() before copy
    r2.link.servoUpdate();
    CHECK(!r2.link.getStatus());                      // data flag was NOT set
}

static void crcRead()
{
    Rig r;
    r.prepareFrame(PRU_READ, 99);
    r.hw.dma.rxBuffer[SPI_BUFF_SIZE - 1] ^= 0x80;
    r.link.frameEnd();
    r.link.tasks();
    CHECK(r.link.dbgReads == 0);
    CHECK(r.link.dbgCrcErrors == 1 && r.link.dbgRejects == 1);
    r.link.servoUpdate();
    CHECK(!r.link.getStatus());

    // valid PRU_READ recovers immediately
    r.frame(PRU_READ, 99);
    r.link.tasks();
    CHECK(r.link.dbgReads == 1);
    r.link.servoUpdate();
    CHECK(r.link.getStatus());
}

static void crcUploadExempt()
{
    Rig r;
    uint8_t buf[SPI_BUFF_SIZE];
    memset(r.hw.dma.rxBuffer, 0x33, SPI_BUFF_SIZE);
    r.hw.dma.header = PRU_UPLOAD;
    r.hw.dma.rxBuffer[60] = 0xDE;
    r.hw.dma.rxBuffer[61] = 0xAD;
    r.hw.dma.rxBuffer[62] = 0xBE;
    r.hw.dma.rxBuffer[63] = 0xEF;
    // ensure byte 63 is NOT the CRC-8 of bytes 0..62
    if (r.hw.dma.rxBuffer[63] == remoraCrc8(r.hw.dma.rxBuffer, SPI_BUFF_SIZE - 1))
    {
        r.hw.dma.rxBuffer[63] ^= 0x01;
    }
    uint8_t expected63 = r.hw.dma.rxBuffer[63];

    r.link.frameEnd();
    r.link.tasks();
    CHECK(r.link.getUploadFrame(buf));
    CHECK(buf[60] == 0xDE && buf[61] == 0xAD && buf[62] == 0xBE && buf[63] == expected63);
    CHECK(r.link.dbgCrcErrors == 0 && r.link.dbgRejects == 0);
    CHECK(rxData.header == 0);
}

static void crcRejectRealign()
{
    Rig r;
    auto sendBadCrc = [&]() {
        r.prepareFrame(PRU_WRITE, 555);
        r.hw.dma.rxBuffer[SPI_BUFF_SIZE - 1] ^= 0x01;
        r.link.frameEnd();
        r.link.tasks();
    };

    for (int i = 0; i < 5; i++) sendBadCrc();
    CHECK(!r.link.getError());
    CHECK(r.hw.restarts == 0);
    sendBadCrc();
    CHECK(r.link.getError());                         // > 5 consecutive bad CRCs
    CHECK(r.link.dbgLastBad == PRU_WRITE);
    for (int i = 0; i < REJECT_REALIGN - 6; i++) sendBadCrc();
    CHECK(r.hw.restarts == 1);                        // REJECT_REALIGN triggers realign()
    CHECK(r.link.dbgCrcErrors == REJECT_REALIGN);
    CHECK(r.link.dbgRejects == REJECT_REALIGN);

    // isolated bad CRCs separated by a good frame never trigger realign()
    Rig r2;
    auto sendBad2 = [&]() {
        r2.prepareFrame(PRU_WRITE, 111);
        r2.hw.dma.rxBuffer[10] ^= 0x02;
        r2.link.frameEnd();
        r2.link.tasks();
    };
    for (int i = 0; i < REJECT_REALIGN - 1; i++) sendBad2();
    r2.frame(PRU_READ); r2.link.tasks();
    for (int i = 0; i < REJECT_REALIGN - 1; i++) sendBad2();
    CHECK(r2.hw.restarts == 0);
    CHECK(r2.link.dbgCrcErrors == 2 * (REJECT_REALIGN - 1));
}

static void prepareTxFrameTest()
{
    volatile txData_t src;
    txData_t dst;
    memset((void*)&src, 0, sizeof(src));
    memset(&dst, 0xCC, sizeof(dst));

    // PRU_DATA, PRU_ESTOP, PRU_OVERTEMP: zero byte 62, stamp CRC-8 at byte 63, do not mutate src
    const int32_t headers[] = {PRU_DATA, PRU_ESTOP, PRU_OVERTEMP};
    for (int32_t hdr : headers)
    {
        src.header = hdr;
        src.jointFeedback[0] = 123456;
        src.processVariable[2] = 42.5f;
        src.inputs = 0xA55A;
        src.spare0 = 0x77;
        src.crc = 0x88;

        RemoraLink::prepareTxFrame(&src, &dst);

        CHECK(dst.header == hdr);
        CHECK(dst.jointFeedback[0] == 123456);
        CHECK(dst.processVariable[2] == 42.5f);
        CHECK(dst.inputs == 0xA55A);
        CHECK(dst.txBuffer[SPI_BUFF_SIZE - 2] == 0x00);
        CHECK(dst.txBuffer[SPI_BUFF_SIZE - 1] == remoraCrc8(dst.txBuffer, SPI_BUFF_SIZE - 1));
        // source must not be mutated
        CHECK(src.spare0 == 0x77 && src.crc == 0x88);
    }

    // PRU_UPLOAD: preserve bytes 60..63 (CRC-32) untouched
    src.header = PRU_UPLOAD;
    src.txBuffer[60] = 0x11;
    src.txBuffer[61] = 0x22;
    src.txBuffer[62] = 0x33;
    src.txBuffer[63] = 0x44;
    RemoraLink::prepareTxFrame(&src, &dst);
    CHECK(dst.header == PRU_UPLOAD);
    CHECK(dst.txBuffer[60] == 0x11 && dst.txBuffer[61] == 0x22 &&
          dst.txBuffer[62] == 0x33 && dst.txBuffer[63] == 0x44);
}

int main(int argc, char** argv)
{
    struct { const char* name; void (*fn)(); } tests[] = {
        {"write", writeFrame}, {"read", readFrame}, {"torn", tornFrames},
        {"torn-reset", tornCountResetsOnGoodFrame}, {"copy-torn", nextFrameDuringCopy},
        {"dma-settle", dmaSettles}, {"queue-full", queueFull}, {"main-loop-starved", mainLoopStarved}, {"late", lateFrameEnd},
        {"bad-header", badHeaders}, {"reject-reset", goodFrameResetsRejects},
        {"idle-rearm", idleRearm}, {"boot", noIdleRearmAtBoot}, {"status", linkStatus},
        {"stop", stopAndRestart}, {"realign-stale", realignDropsStaleFrames}, {"upload", uploadFrame},
        {"crc-vectors", crcVectors}, {"crc-write-bitflips", crcWriteBitflips},
        {"crc-read", crcRead}, {"crc-upload-exempt", crcUploadExempt},
        {"crc-reject-realign", crcRejectRealign}, {"prepare-tx-frame", prepareTxFrameTest},
    };
    for (auto& t : tests)
    {
        if (argc > 1 && std::string(argv[1]) != t.name) continue;
        printf("%s\n", t.name);
        t.fn();
    }
    printf("%s\n", fails ? "FAILED" : "PASSED");
    return fails ? 1 : 0;
}
