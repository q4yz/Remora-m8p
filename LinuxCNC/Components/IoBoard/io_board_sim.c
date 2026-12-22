#include "io_board_core.h"
#include "canProtocol.h"
#include "serialFrame.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SIM_RING_SIZE 4096

typedef struct
{
    uint8_t buf[SIM_RING_SIZE];
    size_t  head;
    size_t  tail;
} sim_ring_t;

static void ring_push(sim_ring_t* r, const uint8_t* data, size_t len)
{
    for (size_t i = 0; i < len; i++)
    {
        size_t next = (r->head + 1u) % SIM_RING_SIZE;
        if (next == r->tail) break;
        r->buf[r->head] = data[i];
        r->head = next;
    }
}

static int ring_pop(sim_ring_t* r, uint8_t* out, size_t max_len)
{
    size_t n = 0;
    while (n < max_len && r->tail != r->head)
    {
        out[n++] = r->buf[r->tail];
        r->tail = (r->tail + 1u) % SIM_RING_SIZE;
    }
    return (int)n;
}

typedef struct
{
    bool    active;
    int32_t pos;
    int32_t target;
    double  speed;
    bool    moving;
    bool    on_input;
    bool    enabled;
} sim_motor_t;

struct io_sim
{
    uint8_t     uuid[6];
    uint8_t     node;
    uint8_t     state;
    uint8_t     expected_mods;
    uint8_t     recv_mods;
    uint16_t    checksum;

    uint16_t    inputs;
    uint16_t    outputs;
    uint16_t    analogs[CAN_NODE_ANALOG];
    int         analog_count;
    sim_motor_t motors[CAN_NODE_POS_MOTORS];
    int         motor_count;

    bool        safe;
    uint32_t    last_hb_ms;
    uint32_t    last_tick_ms;

    serialFrameDecoder_t dec;
    sim_ring_t  to_host;
};

static void sim_send(io_sim_t* s, uint32_t id, bool ext, uint8_t len, const uint8_t* data)
{
    uint8_t wire[SERIAL_FRAME_MAX_WIRE];
    size_t n = serialFrameEncode(id, ext, len, data, wire);
    ring_push(&s->to_host, wire, n);
}

static void sim_send_hb(io_sim_t* s, uint32_t now_ms)
{
    uint8_t d[8] = { s->state, CAN_PROTOCOL_VERSION, 0, 0, 0, 0, 0, 0 };
    memcpy(&d[4], &now_ms, 4);
    sim_send(s, CAN_ID_HEARTBEAT + s->node, false, 8, d);
    s->last_hb_ms = now_ms;
}

static void sim_send_pos_status(io_sim_t* s, int i)
{
    sim_motor_t* m = &s->motors[i];
    uint8_t d[8] = { 0 };
    uint8_t flags = (uint8_t)(i & 0x07u);
    if (m->moving) flags |= POS_ST_MOVING;
    if (m->on_input) flags |= POS_ST_ON_INPUT;
    if (m->enabled) flags |= POS_ST_ENABLED;
    d[0] = flags;
    memcpy(&d[1], &m->pos, 4);
    sim_send(s, CAN_ID_POS_STATUS + s->node, false, 8, d);
}

static void sim_handle_frame(io_sim_t* s, uint32_t id, bool ext, uint8_t len, const uint8_t data[8])
{
    if (ext) return;

    if (id == CAN_ID_LSS && len >= 1)
    {
        if (data[0] == LSS_IDENTIFY)
        {
            uint8_t r[8];
            memcpy(r, s->uuid, 6);
            r[6] = s->state;
            r[7] = s->node;
            uint32_t ext_id = CAN_EXTID_LSS_REPLY | ((uint32_t)s->uuid[3] << 16)
                            | ((uint32_t)s->uuid[4] << 8) | s->uuid[5];
            sim_send(s, ext_id, true, 8, r);
        }
        else if (data[0] == LSS_ASSIGN && len == 8 && memcmp(&data[1], s->uuid, 6) == 0)
        {
            /* as CanNode: a node that has the number already keeps its state and configuration */
            if (data[7] != s->node || s->state == NODE_STATE_UNASSIGNED)
            {
                s->node = data[7];
                s->state = s->node ? NODE_STATE_PREOP : NODE_STATE_UNASSIGNED;
            }
            uint8_t r[8];
            memcpy(r, s->uuid, 6);
            r[6] = s->state;
            r[7] = s->node;
            sim_send(s, CAN_EXTID_LSS_REPLY | canUuidLow24(s->uuid), true, 8, r);
        }
        return;
    }

    if (!s->node) return;

    if (id == (uint32_t)(CAN_ID_CONFIG + s->node) && len == 8)
    {
        uint8_t cmd = data[0];
        uint8_t reply[8] = { cmd, data[1], CFG_OK, 0, 0, 0, 0, 0 };
        if (cmd == CFG_BEGIN)
        {
            s->state = NODE_STATE_PREOP;
            s->expected_mods = data[1];
            s->recv_mods = 0;
            s->checksum = 0;
            s->analog_count = 0;
            s->motor_count = 0;
            memset(s->motors, 0, sizeof(s->motors));
        }
        else if (cmd == CFG_MODULE)
        {
            for (int k = 2; k < 8; k++) s->checksum = (uint16_t)(s->checksum + data[k]);
            if (data[2] == MODULE_ANALOG_IN && data[5] < CAN_NODE_ANALOG)
            {
                if (data[5] + 1 > s->analog_count) s->analog_count = data[5] + 1;
            }
            else if (data[2] == MODULE_POS_MOTOR && data[5] < CAN_NODE_POS_MOTORS)
            {
                s->motors[data[5]].active = true;
                if (data[5] + 1 > s->motor_count) s->motor_count = data[5] + 1;
            }
            s->recv_mods++;
        }
        else if (cmd == CFG_END)
        {
            uint16_t rx_sum = (uint16_t)(data[2] | ((uint16_t)data[3] << 8));
            if (s->recv_mods != s->expected_mods || rx_sum != s->checksum)
            {
                reply[2] = CFG_ERR_CHECKSUM;
            }
            else
            {
                s->state = NODE_STATE_RUNNING;
            }
        }
        sim_send(s, CAN_ID_CONFIG_REPLY + s->node, false, 8, reply);
        return;
    }

    if (id == (uint32_t)(CAN_ID_COMMAND + s->node) && len >= 3)
    {
        s->outputs = (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
        s->safe = (data[2] & CMD_FLAG_SAFE) != 0;
        if (s->safe)
        {
            for (int i = 0; i < s->motor_count; i++)
            {
                s->motors[i].moving = false;
                s->motors[i].enabled = false;
                s->motors[i].target = s->motors[i].pos;
            }
        }
        uint8_t st[2] = { (uint8_t)(s->inputs & 0xFFu), (uint8_t)((s->inputs >> 8) & 0xFFu) };
        sim_send(s, CAN_ID_STATUS + s->node, false, 2, st);
        if (s->analog_count > 0)
        {
            uint8_t an[8] = { 0 };
            for (int i = 0; i < s->analog_count; i++)
            {
                an[i * 2] = (uint8_t)(s->analogs[i] & 0xFFu);
                an[i * 2 + 1] = (uint8_t)((s->analogs[i] >> 8) & 0xFFu);
            }
            sim_send(s, CAN_ID_ANALOG + s->node, false, (uint8_t)(s->analog_count * 2), an);
        }
        return;
    }

    if (id == (uint32_t)(CAN_ID_POS_CMD + s->node) && len >= 2)
    {
        uint8_t idx = data[0] & 0x07u;
        uint8_t cmd = (data[0] >> 4) & 0x0Fu;
        if (idx >= (uint8_t)s->motor_count) return;
        sim_motor_t* m = &s->motors[idx];
        if (cmd == POS_CMD_TARGET && len == 8 && !s->safe)
        {
            int32_t target = 0;
            memcpy(&target, &data[1], 4);
            uint16_t spd10 = (uint16_t)(data[5] | ((uint16_t)data[6] << 8));
            m->target = target;
            m->speed = (double)spd10 * 10.0;
            m->on_input = false;
            m->enabled = true;
            m->moving = (m->target != m->pos && m->speed > 0.0);
            sim_send_pos_status(s, idx);
        }
        else if (cmd == POS_CMD_STOP)
        {
            m->target = m->pos;
            m->moving = false;
            sim_send_pos_status(s, idx);
        }
    }
}

static int sim_write_cb(void* ctx, const uint8_t* buf, size_t len)
{
    io_sim_t* s = (io_sim_t*)ctx;
    for (size_t i = 0; i < len; i++)
    {
        uint32_t id = 0;
        bool ext = false;
        uint8_t flen = 0;
        uint8_t fdata[8] = { 0 };
        if (serialFrameDecoderFeed(&s->dec, buf[i], &id, &ext, &flen, fdata))
        {
            sim_handle_frame(s, id, ext, flen, fdata);
        }
    }
    return (int)len;
}

static int sim_read_cb(void* ctx, uint8_t* buf, size_t max_len)
{
    io_sim_t* s = (io_sim_t*)ctx;
    return ring_pop(&s->to_host, buf, max_len);
}

io_sim_t* io_sim_create(void)
{
    io_sim_t* s = (io_sim_t*)calloc(1, sizeof(*s));
    if (!s) return NULL;
    uint8_t id[6] = { 0x51, 0x4D, 0x00, 0x01, 0x02, 0x03 };
    memcpy(s->uuid, id, 6);
    serialFrameDecoderInit(&s->dec);
    return s;
}

void io_sim_destroy(io_sim_t* sim)
{
    free(sim);
}

void io_sim_attach(io_sim_t* sim, io_transport_t* tr)
{
    tr->ctx = sim;
    tr->write_bytes = sim_write_cb;
    tr->read_bytes = sim_read_cb;
}

void io_sim_tick(io_sim_t* s, uint32_t now_ms)
{
    uint32_t dt = now_ms - s->last_tick_ms;
    s->last_tick_ms = now_ms;
    double dt_s = (double)dt * 0.001;

    if (s->state == NODE_STATE_RUNNING && dt > 0)
    {
        for (int i = 0; i < s->motor_count; i++)
        {
            sim_motor_t* m = &s->motors[i];
            if (!m->moving) continue;
            int32_t rem = m->target - m->pos;
            int32_t step = (int32_t)(m->speed * dt_s + 0.5);
            if (step < 1) step = 1;
            if (abs(rem) <= step)
            {
                m->pos = m->target;
                m->moving = false;
            }
            else
            {
                m->pos += (rem > 0) ? step : -step;
            }
            sim_send_pos_status(s, i);
        }
    }
    if (s->node && (now_ms - s->last_hb_ms) >= CAN_HEARTBEAT_MS)
    {
        sim_send_hb(s, now_ms);
    }
}

void io_sim_set_input(io_sim_t* s, int bit, bool level)
{
    if (bit < 0 || bit >= 16) return;
    if (level) s->inputs |= (uint16_t)(1u << bit);
    else s->inputs &= (uint16_t)~(1u << bit);
}

void io_sim_set_analog(io_sim_t* s, int idx, uint16_t raw_u16)
{
    if (idx < 0 || idx >= CAN_NODE_ANALOG) return;
    s->analogs[idx] = raw_u16;
}

uint16_t io_sim_get_outputs(const io_sim_t* s)
{
    return s->outputs;
}
