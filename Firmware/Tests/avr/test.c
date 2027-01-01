/* PC test of the Remora UART link (remoraUart.h) and the AVR step generator math (stepgen.h):
   frames, CRC, the stream parser, 24-bit counts, the DDS. Linux / WSL: sh Firmware/Tests/avr/run.sh */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "remoraUart.h"
#include "stepgen.h"

static int fails;
#define CHECK(c) do { if (c) printf("  ok   %s\n", #c); else { printf("  FAIL %s\n", #c); fails++; } } while (0)

/* the interrupt's DDS (stepgen.c JOINT): a step when bit STEPGEN_BIT changes; returns the steps,
   *adjacent set if two ticks in a row stepped (the pulse lasts a tick, it needs a low tick between) */
static long dds(int32_t freq, long ticks, int* adjacent)
{
    uint32_t acc = 0;
    int32_t add = stepgenAdd(freq);
    long steps = 0;
    int last = 0;
    *adjacent = 0;
    for (long t = 0; t < ticks; t++)
    {
        uint32_t before = acc, after = acc + (uint32_t)add;
        acc = after;
        int step = ((uint8_t)((before ^ after) >> 16) & (1u << (STEPGEN_BIT - 16))) != 0;
        if (step && last) *adjacent = 1;
        last = step;
        if (step) steps += add > 0 ? 1 : -1;
    }
    return steps;
}

int main(int argc, char** argv)
{
    const char* sc = argc > 1 ? argv[1] : "";
    printf("== %s\n", sc);

    if (!strcmp(sc, "crc")) {
        /* CRC-16/MCRF4XX: the avr-libc _crc_ccitt_update polynomial with start 0xFFFF */
        CHECK(ruCrc((const uint8_t*)"123456789", 9) == 0x6F91);
    }
    else if (!strcmp(sc, "frames")) {
        ruCommand_t c = { 7, 0x0B, { 10000, -123456, 0, RU_FREQ_MAX + 5 }, 0x8001, { 0, 5000, 10000 } }, c2;
        uint8_t f[RU_CMD_LEN];
        ruPackCommand(&c, f);
        ruUnpackCommand(f, &c2);
        CHECK(f[0] == RU_SYNC && f[1] == RU_TYPE_CMD && c2.seq == 7 && c2.enable == 0x0B);
        CHECK(c2.freq[0] == 10000 && c2.freq[1] == -123456 && c2.freq[2] == 0 && c2.freq[3] == RU_FREQ_MAX);
        CHECK(c2.outputs == 0x8001 && c2.duty[1] == 5000 && c2.duty[2] == 10000);

        ruReply_t r = { 9, RU_ST_RESET | 0x03, RU_VERSION, { 0xFFFFFF, 1, 0x123456, 0 }, 0x0047, { 65472, 1234 } }, r2;
        uint8_t g[RU_REPLY_LEN];
        ruPackReply(&r, g);
        ruUnpackReply(g, &r2);
        CHECK(g[0] == RU_SYNC && g[1] == RU_TYPE_REPLY && r2.seq == 9 && r2.status == r.status && r2.version == RU_VERSION);
        CHECK(r2.count[0] == 0xFFFFFF && r2.count[1] == 1 && r2.count[2] == 0x123456 && r2.count[3] == 0);
        CHECK(r2.inputs == 0x0047 && r2.adc[0] == 65472 && r2.adc[1] == 1234);
        printf("  command %d bytes, reply %d bytes: %.2f ms each way at %d baud\n", RU_CMD_LEN, RU_REPLY_LEN,
               RU_CMD_LEN * 10.0 * 1000.0 / RU_BAUD, RU_BAUD);
        CHECK(RU_CMD_LEN * 10 * 1000 / RU_BAUD < 1 && RU_REPLY_LEN * 10 * 1000 / RU_BAUD < 1);   /* < 1 ms */
    }
    else if (!strcmp(sc, "parser")) {
        ruParser_t p;
        ruParserInit(&p, RU_TYPE_CMD, RU_CMD_LEN);
        ruCommand_t c = { 1, 0x0F, { 100, 200, 300, 400 }, 0, { 0, 0, 0 } }, out;
        uint8_t f[RU_CMD_LEN];
        ruPackCommand(&c, f);

        /* console text and a stray sync byte in front, then the frame */
        const char* text = "Remora AVR, up 3 s\r\n";
        int got = 0;
        for (const char* t = text; *t; t++) got += ruParserFeed(&p, (uint8_t)*t);
        got += ruParserFeed(&p, RU_SYNC);
        for (int i = 0; i < RU_CMD_LEN; i++) if (ruParserFeed(&p, f[i])) { got++; ruUnpackCommand(p.frame, &out); }
        CHECK(got == 1 && out.freq[3] == 400);

        /* a corrupted frame is dropped, the one after it is taken */
        uint8_t bad[RU_CMD_LEN];
        memcpy(bad, f, sizeof(bad));
        bad[10] ^= 0x40;
        got = 0;
        for (int i = 0; i < RU_CMD_LEN; i++) got += ruParserFeed(&p, bad[i]);
        c.seq = 2;
        ruPackCommand(&c, f);
        for (int i = 0; i < RU_CMD_LEN; i++) if (ruParserFeed(&p, f[i])) { got++; ruUnpackCommand(p.frame, &out); }
        CHECK(got == 1 && out.seq == 2 && p.bad >= 1);

        /* a frame cut short (bytes lost) followed by a full one */
        got = 0;
        for (int i = 0; i < 12; i++) got += ruParserFeed(&p, f[i]);
        c.seq = 3;
        ruPackCommand(&c, f);
        for (int i = 0; i < RU_CMD_LEN; i++) if (ruParserFeed(&p, f[i])) { got++; ruUnpackCommand(p.frame, &out); }
        for (int i = 0; i < RU_CMD_LEN; i++) if (ruParserFeed(&p, f[i])) { got++; ruUnpackCommand(p.frame, &out); }
        printf("  after a cut frame: %d frame(s), %u bad\n", got, p.bad);
        CHECK(got >= 1 && out.seq == 3);

        /* frames back to back, 1000 of them */
        got = 0;
        for (int k = 0; k < 1000; k++)
        {
            c.seq = (uint8_t)k;
            c.freq[0] = k * 7 - 3000;
            ruPackCommand(&c, f);
            for (int i = 0; i < RU_CMD_LEN; i++) if (ruParserFeed(&p, f[i])) { got++; ruUnpackCommand(p.frame, &out); }
        }
        CHECK(got == 1000 && out.freq[0] == 999 * 7 - 3000);

        /* random noise never makes a frame */
        srand(1);
        got = 0;
        for (int i = 0; i < 200000; i++) got += ruParserFeed(&p, (uint8_t)(rand() & 0xFF) == 0x5A ? RU_SYNC : (uint8_t)rand());
        printf("  200000 noise bytes: %d frame(s)\n", got);
        CHECK(got == 0);
    }
    else if (!strcmp(sc, "count24")) {
        CHECK(ruDelta24(5, 0xFFFFFE) == 7);
        CHECK(ruDelta24(0xFFFFFE, 5) == -7);
        CHECK(ruDelta24(0x123456, 0x123456) == 0);
        /* the host extends the board's 24-bit counts through many wraps */
        int32_t board = 0, host = 0;
        uint32_t raw = 0;
        for (int k = 0; k < 5000; k++)
        {
            board += (k % 3 == 0 ? -4000 : 9000);
            uint32_t r = (uint32_t)board & 0xFFFFFF;
            host += ruDelta24(r, raw);
            raw = r;
        }
        CHECK(host == board);
    }
    else if (!strcmp(sc, "dds")) {
        int adj;
        long s = dds(10000, STEPGEN_BASE_FREQ, &adj);
        printf("  10 kHz: %ld steps in 1 s\n", s);
        CHECK(labs(s - 10000) <= 1 && !adj);
        s = dds(-1234, STEPGEN_BASE_FREQ, &adj);
        CHECK(labs(s + 1234) <= 1 && !adj);
        s = dds(1, STEPGEN_BASE_FREQ * 10, &adj);
        CHECK(s >= 9 && s <= 11);                           /* 1 step / s over 10 s */
        s = dds(50000, STEPGEN_BASE_FREQ, &adj);            /* limited to half the base frequency */
        CHECK(labs(s - STEPGEN_FREQ_MAX) <= 1 && !adj);
        /* frequency error of the 24.8 fixed point add value */
        double worst = 0;
        for (int32_t f = 100; f <= STEPGEN_FREQ_MAX; f += 97)
        {
            double real = (double)stepgenAdd(f) * STEPGEN_BASE_FREQ / (1 << STEPGEN_BIT);
            double e = fabs(real - f) / f;
            if (e > worst) worst = e;
        }
        printf("  worst frequency error %.4f %%\n", worst * 100);
        CHECK(worst < 0.0005);
    }
    else if (!strcmp(sc, "thermistor")) {
        /* the board's heater limits (board.h) against the host's Beta formula, Ender 3 stock */
        const double beta = 3950, r0 = 100000, t0 = 25, pull = 4700;
        const int adc[] = { 45, 440 }; const char* what[] = { "hotend cut (HOTEND_ADC_HOT 45)", "bed cut (BED_ADC_HOT 440)" };
        for (int i = 0; i < 2; i++)
        {
            double a16 = adc[i] * 64.0;
            double r = pull / ((65536.0 / a16) - 1.0);
            double t = 1.0 / ((1.0 / (t0 + 273.15)) + (log(r / r0) / beta)) - 273.15;
            printf("  %s at %.0f C\n", what[i], t);
            CHECK(i == 0 ? (t > 270 && t < 290) : (t > 120 && t < 130));
        }
    }
    printf("%s\n", fails ? "FAILED" : "passed");
    return fails != 0;
}
