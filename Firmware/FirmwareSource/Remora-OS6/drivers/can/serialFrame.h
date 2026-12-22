#ifndef SERIALFRAME_H
#define SERIALFRAME_H

/***********************************************************************
    SLIP + CRC-8 framing for Remora node frames (canFrame_t) over UART.

    Shared between the node firmware (SerialCanBus) and the host C HAL
    component (io-board) so there is one framing implementation.

    Wire format inside SLIP delimiters (0xC0):
      Standard ID (extended == 0):
        [len, id_lo, id_hi, data[0..len-1], crc8]
      Extended ID (extended == 1):
        [0x80 | len, id0, id1, id2, id3, data[0..len-1], crc8]

    CRC-8 uses polynomial 0x07 (init 0x00) over all preceding payload bytes.
************************************************************************/

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

// The line speed, for both ends: the only place it is set. The node's is fixed; io-board's --baud
// (baud_rate in the machine config) must be the same. 40 us per byte, 25 kB/s: ten times what the
// node protocol needs.
#define SERIAL_NODE_BAUD_DEFAULT    250000

#define SLIP_END        0xC0u
#define SLIP_ESC        0xDBu
#define SLIP_ESC_END    0xDCu
#define SLIP_ESC_ESC    0xDDu

#define SERIAL_FRAME_MAX_RAW    16u
#define SERIAL_FRAME_MAX_WIRE   (SERIAL_FRAME_MAX_RAW * 2u + 2u)

static inline uint8_t serialFrameCrc8(const uint8_t* data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
        {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static inline size_t serialFrameEncode(uint32_t id, bool extended, uint8_t len,
                                       const uint8_t* data, uint8_t* out)
{
    if (len > 8u) len = 8u;
    uint8_t raw[SERIAL_FRAME_MAX_RAW];
    size_t n = 0;
    raw[n++] = (uint8_t)((extended ? 0x80u : 0x00u) | len);
    raw[n++] = (uint8_t)(id & 0xFFu);
    raw[n++] = (uint8_t)((id >> 8) & 0xFFu);
    if (extended)
    {
        raw[n++] = (uint8_t)((id >> 16) & 0xFFu);
        raw[n++] = (uint8_t)((id >> 24) & 0xFFu);
    }
    for (uint8_t i = 0; i < len; i++) raw[n++] = data[i];
    raw[n] = serialFrameCrc8(raw, n);
    n++;

    size_t w = 0;
    out[w++] = SLIP_END;
    for (size_t i = 0; i < n; i++)
    {
        if (raw[i] == SLIP_END)
        {
            out[w++] = SLIP_ESC;
            out[w++] = SLIP_ESC_END;
        }
        else if (raw[i] == SLIP_ESC)
        {
            out[w++] = SLIP_ESC;
            out[w++] = SLIP_ESC_ESC;
        }
        else
        {
            out[w++] = raw[i];
        }
    }
    out[w++] = SLIP_END;
    return w;
}

typedef struct
{
    uint8_t buf[SERIAL_FRAME_MAX_RAW];
    uint8_t pos;
    bool    esc;
    bool    overflow;
    uint16_t errors;
} serialFrameDecoder_t;

static inline void serialFrameDecoderInit(serialFrameDecoder_t* d)
{
    d->pos = 0;
    d->esc = false;
    d->overflow = false;
    d->errors = 0;
}

// Feed one byte. Returns true when a valid frame was decoded into out_*.
static inline bool serialFrameDecoderFeed(serialFrameDecoder_t* d, uint8_t byte,
                                          uint32_t* outId, bool* outExtended,
                                          uint8_t* outLen, uint8_t outData[8])
{
    if (byte == SLIP_END)
    {
        uint8_t n = d->pos;
        bool ovf = d->overflow;
        d->pos = 0;
        d->esc = false;
        d->overflow = false;
        if (ovf || n == 0)
        {
            if (ovf) d->errors++;
            return false;
        }
        if (n < 4)
        {
            d->errors++;
            return false;
        }
        uint8_t crc = serialFrameCrc8(d->buf, (size_t)(n - 1));
        if (crc != d->buf[n - 1])
        {
            d->errors++;
            return false;
        }
        bool ext = (d->buf[0] & 0x80u) != 0;
        uint8_t len = d->buf[0] & 0x0Fu;
        size_t hdr = ext ? 5u : 3u;
        if (len > 8u || (hdr + len + 1u) != n)
        {
            d->errors++;
            return false;
        }
        if (ext)
        {
            *outId = (uint32_t)d->buf[1]
                   | ((uint32_t)d->buf[2] << 8)
                   | ((uint32_t)d->buf[3] << 16)
                   | ((uint32_t)d->buf[4] << 24);
        }
        else
        {
            *outId = (uint32_t)d->buf[1] | ((uint32_t)d->buf[2] << 8);
        }
        *outExtended = ext;
        *outLen = len;
        for (uint8_t i = 0; i < len; i++) outData[i] = d->buf[hdr + i];
        return true;
    }

    if (d->esc)
    {
        d->esc = false;
        if (byte == SLIP_ESC_END) byte = SLIP_END;
        else if (byte == SLIP_ESC_ESC) byte = SLIP_ESC;
        else { d->overflow = true; return false; }
    }
    else if (byte == SLIP_ESC)
    {
        d->esc = true;
        return false;
    }

    if (d->pos < SERIAL_FRAME_MAX_RAW)
    {
        d->buf[d->pos++] = byte;
    }
    else
    {
        d->overflow = true;
    }
    return false;
}

#endif
