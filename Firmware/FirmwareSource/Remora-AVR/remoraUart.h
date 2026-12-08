#ifndef REMORA_UART_H
#define REMORA_UART_H

/***********************************************************************
    Remora UART link, version 1: the frames between the LinuxCNC
    component remora-uart and an 8-bit Remora board (Creality v1.1.4,
    ATmega1284P). Shared by the firmware (Firmware/FirmwareSource/
    Remora-AVR), the component (LinuxCNC/Components/Remora-uart, a copy
    of this file, kept identical by the PC test) and the PC test.

    500 kbaud, 8N1, no flow control. Every servo period LinuxCNC sends a
    COMMAND, the board answers each with a REPLY right away. 26 + 25
    bytes, about 0.5 ms each way: the reply to a command is read one or
    two servo periods later, the component carries on (dead reckoning)
    through a missing one.

        COMMAND  host -> board, 26 bytes
           0     RU_SYNC
           1     RU_TYPE_CMD
           2     sequence
           3     joint enable bits (joints 0 ... 3)
           4     4 x int24 step frequency, steps / s, little endian
          16     uint16 digital outputs
          18     3 x uint16 PWM duty 0 ... RU_DUTY_FULL (hotend, bed, fan)
          24     CRC (ruCrc over bytes 1 ... 23), little endian

        REPLY    board -> host, 25 bytes
           0     RU_SYNC
           1     RU_TYPE_REPLY
           2     sequence of the command answered
           3     RU_ST_* status
           4     RU_VERSION
           5     4 x the low 24 bits of the step counts
          17     uint16 digital inputs
          19     2 x uint16 ADC 0 ... 65535 (hotend, bed thermistor)
          23     CRC over bytes 1 ... 22

    A byte stream: the receiver looks for RU_SYNC and the type, and takes
    a frame only with a correct CRC (CRC-CCITT, the avr-libc
    _crc_ccitt_update polynomial, start 0xFFFF). The CRC never matches
    console text (only ASCII), so the debug console of the firmware can
    share the USB serial port while no link is running there.

    Without a COMMAND for RU_TIMEOUT_MS the board stops: joints stopped,
    drivers disabled, heaters, fan and outputs off (RU_ST_TIMEOUT).
************************************************************************/

#include <stdint.h>
#include <string.h>

#define RU_VERSION          1
#define RU_BAUD             500000
#define RU_SYNC             0xA5
#define RU_TYPE_CMD         0x01
#define RU_TYPE_REPLY       0x81

#define RU_JOINTS           4
#define RU_PWMS             3               // hotend heater, bed heater, part fan
#define RU_ADCS             2               // hotend, bed thermistor
#define RU_DUTY_FULL        10000           // 100.00 %
#define RU_FREQ_MAX         8388607         // int24
#define RU_TIMEOUT_MS       100

#define RU_CMD_LEN          26
#define RU_REPLY_LEN        25
#define RU_FRAME_MAX        26

// REPLY status
#define RU_ST_ENABLED       0x0F            // joints enabled
#define RU_ST_TIMEOUT       0x10            // no COMMAND for RU_TIMEOUT_MS before this one: everything was off
#define RU_ST_HEATER_CUT    0x20            // the board's own heater limit cut a heater (too hot, sensor open / shorted)
#define RU_ST_RESET         0x40            // the first replies after a reset of the board: the step counts start at 0
#define RU_ST_WATCHDOG      0x80            // that reset was the watchdog


static inline uint16_t ruCrcUpdate(uint16_t crc, uint8_t data)
{
    // the C version of avr-libc's _crc_ccitt_update
    data ^= (uint8_t)crc;
    data ^= (uint8_t)(data << 4);
    return (uint16_t)(((((uint16_t)data << 8) | (crc >> 8)) ^ (uint8_t)(data >> 4) ^ ((uint16_t)data << 3)));
}

static inline uint16_t ruCrc(const uint8_t* p, uint8_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) crc = ruCrcUpdate(crc, *p++);
    return crc;
}

static inline void ruPut16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline uint16_t ruGet16(const uint8_t* p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline void ruPut24(uint8_t* p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); }
static inline uint32_t ruGetU24(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}
static inline int32_t ruGetS24(const uint8_t* p)
{
    uint32_t v = ruGetU24(p);
    return (v & 0x800000UL) ? (int32_t)(v | 0xFF000000UL) : (int32_t)v;
}

// difference of two 24-bit counts, -2^23 ... 2^23 - 1
static inline int32_t ruDelta24(uint32_t now, uint32_t before)
{
    uint32_t d = (now - before) & 0xFFFFFFUL;
    return (d & 0x800000UL) ? (int32_t)(d | 0xFF000000UL) : (int32_t)d;
}


typedef struct
{
    uint8_t  seq;
    uint8_t  enable;                        // joint enable bits
    int32_t  freq[RU_JOINTS];               // steps / s
    uint16_t outputs;
    uint16_t duty[RU_PWMS];                 // 0 ... RU_DUTY_FULL
} ruCommand_t;

typedef struct
{
    uint8_t  seq;
    uint8_t  status;                        // RU_ST_*
    uint8_t  version;
    uint32_t count[RU_JOINTS];              // low 24 bits
    uint16_t inputs;
    uint16_t adc[RU_ADCS];
} ruReply_t;


static inline void ruPackCommand(const ruCommand_t* c, uint8_t* f)
{
    f[0] = RU_SYNC;
    f[1] = RU_TYPE_CMD;
    f[2] = c->seq;
    f[3] = c->enable;
    for (int i = 0; i < RU_JOINTS; i++)
    {
        int32_t v = c->freq[i];
        if (v > RU_FREQ_MAX) v = RU_FREQ_MAX;
        else if (v < -RU_FREQ_MAX) v = -RU_FREQ_MAX;
        ruPut24(&f[4 + 3 * i], (uint32_t)v);
    }
    ruPut16(&f[16], c->outputs);
    for (int i = 0; i < RU_PWMS; i++) ruPut16(&f[18 + 2 * i], c->duty[i]);
    ruPut16(&f[24], ruCrc(&f[1], 23));
}

static inline void ruUnpackCommand(const uint8_t* f, ruCommand_t* c)
{
    c->seq = f[2];
    c->enable = f[3];
    for (int i = 0; i < RU_JOINTS; i++) c->freq[i] = ruGetS24(&f[4 + 3 * i]);
    c->outputs = ruGet16(&f[16]);
    for (int i = 0; i < RU_PWMS; i++) c->duty[i] = ruGet16(&f[18 + 2 * i]);
}

static inline void ruPackReply(const ruReply_t* r, uint8_t* f)
{
    f[0] = RU_SYNC;
    f[1] = RU_TYPE_REPLY;
    f[2] = r->seq;
    f[3] = r->status;
    f[4] = r->version;
    for (int i = 0; i < RU_JOINTS; i++) ruPut24(&f[5 + 3 * i], r->count[i]);
    ruPut16(&f[17], r->inputs);
    for (int i = 0; i < RU_ADCS; i++) ruPut16(&f[19 + 2 * i], r->adc[i]);
    ruPut16(&f[23], ruCrc(&f[1], 22));
}

static inline void ruUnpackReply(const uint8_t* f, ruReply_t* r)
{
    r->seq = f[2];
    r->status = f[3];
    r->version = f[4];
    for (int i = 0; i < RU_JOINTS; i++) r->count[i] = ruGetU24(&f[5 + 3 * i]);
    r->inputs = ruGet16(&f[17]);
    for (int i = 0; i < RU_ADCS; i++) r->adc[i] = ruGet16(&f[19 + 2 * i]);
}


// receiver of one frame type in a byte stream: resynchronises on the next RU_SYNC after garbage or a
// wrong CRC. ruParserFeed returns 1 when frame holds a complete, checked frame (valid until the next feed)
typedef struct
{
    uint8_t  type;
    uint8_t  need;                          // frame length
    uint8_t  len;
    uint8_t  frame[RU_FRAME_MAX];
    uint16_t bad;                           // frames with a wrong CRC
} ruParser_t;

static inline void ruParserInit(ruParser_t* p, uint8_t type, uint8_t need)
{
    p->type = type;
    p->need = need;
    p->len = 0;
    p->bad = 0;
}

static inline void ruParserDrop(ruParser_t* p, uint8_t n)
{
    memmove(p->frame, p->frame + n, p->len - n);
    p->len = (uint8_t)(p->len - n);
}

static inline int ruParserFeed(ruParser_t* p, uint8_t b)
{
    if (p->len >= p->need) p->len = 0;      // the last frame was taken
    p->frame[p->len++] = b;
    for (;;)
    {
        if (p->len == 0) return 0;
        if (p->frame[0] != RU_SYNC) { ruParserDrop(p, 1); continue; }
        if (p->len >= 2 && p->frame[1] != p->type) { ruParserDrop(p, 1); continue; }
        if (p->len < p->need) return 0;
        if (ruCrc(&p->frame[1], (uint8_t)(p->need - 3)) == ruGet16(&p->frame[p->need - 2])) return 1;
        p->bad++;
        ruParserDrop(p, 1);                 // a sync byte inside the frame may start the real one
    }
}

#endif
