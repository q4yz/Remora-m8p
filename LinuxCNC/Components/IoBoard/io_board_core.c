#define _POSIX_C_SOURCE 200809L

#include "io_board_core.h"
#include "canProtocol.h"
#include "serialFrame.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define IO_LINK_TIMEOUT_MS  500u
#define IO_RETRY_MS         80u
#define IO_COMMAND_MS       20u

static void port_init(io_cmd_port_t* p)
{
    memset(p, 0, sizeof(*p));
    p->done = true;
    p->active_motor_idx = -1;
}

void io_board_init(io_board_t* b)
{
    memset(b, 0, sizeof(*b));
    snprintf(b->board_name, sizeof(b->board_name), "io");
    b->baud_rate = 1000000;
    b->period_ms = 10;
    b->node_id = 1;
    b->enable = true;
    port_init(&b->cmd);
    port_init(&b->manual);
    b->follow.active_motor_idx = -1;
}

bool io_board_parse_pin(const char* s, uint8_t* out_pin)
{
    if (!s || !s[0] || (s[0] == '-' && s[1] == '\0'))
    {
        *out_pin = CAN_PIN_NONE;
        return true;
    }
    if (toupper((unsigned char)s[0]) != 'P') return false;
    char port = (char)toupper((unsigned char)s[1]);
    if (port < 'A' || port > 'K') return false;
    const char* p = s + 2;
    if (*p == '_') p++;
    if (!isdigit((unsigned char)*p)) return false;
    char* end = NULL;
    long num = strtol(p, &end, 10);
    if (end == p || *end != '\0' || num < 0 || num > 15) return false;
    *out_pin = (uint8_t)(((port - 'A') << 4) | (num & 0x0F));
    return true;
}

static bool parse_input_arg(io_board_t* b, const char* arg)
{
    if (b->input_count >= IO_MAX_INPUTS) return false;
    const char* eq = strchr(arg, '=');
    const char* col = eq ? strchr(eq + 1, ':') : NULL;
    if (!eq) return false;
    io_input_t* in = &b->inputs[b->input_count];
    size_t nlen = (size_t)(eq - arg);
    if (nlen == 0 || nlen >= IO_NAME_MAX) return false;
    memcpy(in->name, arg, nlen);
    in->name[nlen] = '\0';

    char pin_buf[16];
    size_t plen = col ? (size_t)(col - (eq + 1)) : strlen(eq + 1);
    if (plen == 0 || plen >= sizeof(pin_buf)) return false;
    memcpy(pin_buf, eq + 1, plen);
    pin_buf[plen] = '\0';
    if (!io_board_parse_pin(pin_buf, &in->pin) || in->pin == CAN_PIN_NONE) return false;

    in->flags = col ? (uint8_t)atoi(col + 1) : 0;
    in->bit = (uint8_t)b->input_count;
    in->value = false;
    b->input_count++;
    return true;
}

static bool parse_output_arg(io_board_t* b, const char* arg)
{
    if (b->output_count >= IO_MAX_OUTPUTS) return false;
    const char* eq = strchr(arg, '=');
    const char* col = eq ? strchr(eq + 1, ':') : NULL;
    if (!eq) return false;
    io_output_t* out = &b->outputs[b->output_count];
    size_t nlen = (size_t)(eq - arg);
    if (nlen == 0 || nlen >= IO_NAME_MAX) return false;
    memcpy(out->name, arg, nlen);
    out->name[nlen] = '\0';

    char pin_buf[16];
    size_t plen = col ? (size_t)(col - (eq + 1)) : strlen(eq + 1);
    if (plen == 0 || plen >= sizeof(pin_buf)) return false;
    memcpy(pin_buf, eq + 1, plen);
    pin_buf[plen] = '\0';
    if (!io_board_parse_pin(pin_buf, &out->pin) || out->pin == CAN_PIN_NONE) return false;

    out->flags = col ? (uint8_t)atoi(col + 1) : 0;
    out->bit = (uint8_t)b->output_count;
    out->value = false;
    b->output_count++;
    return true;
}

static bool parse_analog_arg(io_board_t* b, const char* arg)
{
    if (b->analog_count >= IO_MAX_ANALOGS) return false;
    const char* eq = strchr(arg, '=');
    if (!eq) return false;
    io_analog_t* an = &b->analogs[b->analog_count];
    size_t nlen = (size_t)(eq - arg);
    if (nlen == 0 || nlen >= IO_NAME_MAX) return false;
    memcpy(an->name, arg, nlen);
    an->name[nlen] = '\0';
    if (!io_board_parse_pin(eq + 1, &an->pin) || an->pin == CAN_PIN_NONE) return false;
    an->index = (uint8_t)b->analog_count;
    an->value = 0.0;
    b->analog_count++;
    return true;
}

/* Format: name=STEP,DIR,ENABLE:flags[:global_id:steps_per_mm:accel] */
static bool parse_motor_arg(io_board_t* b, const char* arg)
{
    if (b->motor_count >= IO_MAX_MOTORS) return false;
    const char* eq = strchr(arg, '=');
    if (!eq) return false;
    io_motor_t* m = &b->motors[b->motor_count];
    memset(m, 0, sizeof(*m));
    size_t nlen = (size_t)(eq - arg);
    if (nlen == 0 || nlen >= IO_NAME_MAX) return false;
    memcpy(m->name, arg, nlen);
    m->name[nlen] = '\0';

    char buf[160];
    snprintf(buf, sizeof(buf), "%s", eq + 1);
    char* save = NULL;
    char* pins_tok = strtok_r(buf, ":", &save);
    char* flags_tok = strtok_r(NULL, ":", &save);
    char* id_tok = strtok_r(NULL, ":", &save);
    char* spm_tok = strtok_r(NULL, ":", &save);
    char* acc_tok = strtok_r(NULL, ":", &save);
    if (!pins_tok) return false;

    char* psave = NULL;
    char* step_s = strtok_r(pins_tok, ",", &psave);
    char* dir_s = strtok_r(NULL, ",", &psave);
    char* en_s = strtok_r(NULL, ",", &psave);
    if (!step_s || !dir_s) return false;
    if (!io_board_parse_pin(step_s, &m->step_pin) || m->step_pin == CAN_PIN_NONE) return false;
    if (!io_board_parse_pin(dir_s, &m->dir_pin) || m->dir_pin == CAN_PIN_NONE) return false;
    if (!io_board_parse_pin(en_s ? en_s : "-", &m->enable_pin)) return false;

    m->flags = flags_tok ? (uint8_t)atoi(flags_tok) : 0;
    m->local_idx = (uint8_t)b->motor_count;
    m->global_id = id_tok ? atoi(id_tok) : b->motor_count;
    m->steps_per_mm = (spm_tok && atof(spm_tok) > 0.0) ? atof(spm_tok) : 100.0;
    m->accel_mm_s2 = acc_tok ? atof(acc_tok) : 500.0;
    m->mode = IO_MODE_IDLE;
    b->motor_count++;
    return true;
}

bool io_board_parse_args(io_board_t* b, int argc, char** argv)
{
    for (int i = 1; i < argc; i++)
    {
        const char* a = argv[i];
        if (strncmp(a, "--name=", 7) == 0)
            snprintf(b->board_name, sizeof(b->board_name), "%s", a + 7);
        else if (strncmp(a, "--serial=", 9) == 0)
            snprintf(b->serial_dev, sizeof(b->serial_dev), "%s", a + 9);
        else if (strncmp(a, "--baud=", 7) == 0)
            b->baud_rate = atoi(a + 7);
        else if (strncmp(a, "--period=", 9) == 0)
            b->period_ms = atoi(a + 9);
        else if (strcmp(a, "--sim") == 0)
            b->use_sim = true;
        else if (strncmp(a, "--input=", 8) == 0)
        {
            if (!parse_input_arg(b, a + 8)) return false;
        }
        else if (strncmp(a, "--output=", 9) == 0)
        {
            if (!parse_output_arg(b, a + 9)) return false;
        }
        else if (strncmp(a, "--analog=", 9) == 0)
        {
            if (!parse_analog_arg(b, a + 9)) return false;
        }
        else if (strncmp(a, "--motor=", 8) == 0)
        {
            if (!parse_motor_arg(b, a + 8)) return false;
        }
    }
    if (b->period_ms < 2) b->period_ms = 2;
    if (b->baud_rate <= 0) b->baud_rate = 1000000;
    return true;
}

/* ---- Wire framing helpers --------------------------------------------- */

static void send_frame(io_board_t* b, uint32_t id, bool ext, uint8_t len, const uint8_t* data)
{
    if (!b->transport.write_bytes) return;
    uint8_t wire[SERIAL_FRAME_MAX_WIRE];
    size_t n = serialFrameEncode(id, ext, len, data, wire);
    b->transport.write_bytes(b->transport.ctx, wire, n);
}

static int total_modules(const io_board_t* b)
{
    return b->input_count + b->output_count + b->analog_count + b->motor_count;
}

static void build_module_record(const io_board_t* b, int idx, uint8_t out[6])
{
    memset(out, 0, 6);
    if (idx < b->input_count)
    {
        const io_input_t* in = &b->inputs[idx];
        uint8_t flags = 0;
        if (in->flags & 1u) flags |= DPIN_INVERT;
        uint8_t pull = (in->flags >> 1) & 3u;
        if (pull == 1u) flags |= (DPIN_MOD_PULLUP << DPIN_MOD_SHIFT);
        else if (pull == 2u) flags |= (DPIN_MOD_PULLDOWN << DPIN_MOD_SHIFT);
        out[0] = MODULE_DIGITAL_PIN;
        out[1] = in->pin;
        out[2] = flags;
        out[3] = in->bit;
        return;
    }
    idx -= b->input_count;
    if (idx < b->output_count)
    {
        const io_output_t* o = &b->outputs[idx];
        uint8_t flags = DPIN_OUTPUT | ((o->flags & 1u) ? DPIN_INVERT : 0);
        out[0] = MODULE_DIGITAL_PIN;
        out[1] = o->pin;
        out[2] = flags;
        out[3] = o->bit;
        return;
    }
    idx -= b->output_count;
    if (idx < b->analog_count)
    {
        const io_analog_t* an = &b->analogs[idx];
        out[0] = MODULE_ANALOG_IN;
        out[1] = an->pin;
        out[2] = 0;
        out[3] = an->index;
        return;
    }
    idx -= b->analog_count;
    if (idx < b->motor_count)
    {
        const io_motor_t* m = &b->motors[idx];
        out[0] = MODULE_POS_MOTOR;
        out[1] = m->step_pin;
        out[2] = m->flags;
        out[3] = m->local_idx;
        out[4] = m->dir_pin;
        out[5] = m->enable_pin;
    }
}

static void send_pos_target(io_board_t* b, const io_motor_t* m, int32_t target_steps, double speed_mm_s)
{
    uint8_t d[8];
    d[0] = (uint8_t)((POS_CMD_TARGET << 4) | (m->local_idx & 0x07u));
    memcpy(&d[1], &target_steps, 4);
    double spd_hz = fabs(speed_mm_s) * m->steps_per_mm;
    if (spd_hz < 10.0) spd_hz = 10.0;
    uint32_t spd10 = (uint32_t)(spd_hz / 10.0 + 0.5);
    if (spd10 > 65535u) spd10 = 65535u;
    d[5] = (uint8_t)(spd10 & 0xFFu);
    d[6] = (uint8_t)((spd10 >> 8) & 0xFFu);
    double acc_hz = m->accel_mm_s2 * m->steps_per_mm;
    uint32_t acc_code = (acc_hz <= 0.0) ? 0u : (uint32_t)(acc_hz / 200.0 + 0.5);
    if (acc_code > 255u) acc_code = 255u;
    d[7] = (uint8_t)acc_code;
    send_frame(b, CAN_ID_POS_CMD + b->node_id, false, 8, d);
}

static void send_pos_stop(io_board_t* b, const io_motor_t* m, bool hard)
{
    uint8_t d[8] = { 0 };
    d[0] = (uint8_t)((POS_CMD_STOP << 4) | (m->local_idx & 0x07u));
    d[1] = hard ? 1u : 0u;
    send_frame(b, CAN_ID_POS_CMD + b->node_id, false, 8, d);
}

static void send_command(io_board_t* b)
{
    uint16_t outs = 0;
    for (int i = 0; i < b->output_count; i++)
    {
        if (b->outputs[i].value) outs |= (uint16_t)(1u << b->outputs[i].bit);
    }
    uint8_t d[8] = { 0 };
    d[0] = (uint8_t)(outs & 0xFFu);
    d[1] = (uint8_t)((outs >> 8) & 0xFFu);
    /* safe flag: set when E-stop gate (enable) is FALSE */
    d[2] = b->enable ? 0u : CMD_FLAG_SAFE;
    send_frame(b, CAN_ID_COMMAND + b->node_id, false, 8, d);
}

static int find_motor_by_global_id(const io_board_t* b, int global_id)
{
    for (int i = 0; i < b->motor_count; i++)
    {
        if (b->motors[i].global_id == global_id) return i;
    }
    return -1;
}

static void finish_port(io_cmd_port_t* p, bool error, int err_code, bool on_sensor, double moved)
{
    p->active = false;
    p->active_motor_idx = -1;
    p->error = error;
    p->error_code = (double)err_code;
    p->on_sensor = on_sensor;
    p->moved = moved;
    /* Level-ack race fix: keep done=false while start is still high */
    if (p->start)
    {
        p->done = false;
        p->pending_done = true;
    }
    else
    {
        p->done = true;
        p->pending_done = false;
    }
}

static void abort_all_motors(io_board_t* b, int err_code, bool hard)
{
    for (int i = 0; i < b->motor_count; i++)
    {
        io_motor_t* m = &b->motors[i];
        if (m->moving || m->mode != IO_MODE_IDLE)
        {
            if (b->connected) send_pos_stop(b, m, hard);
            m->board_moving = false;
            m->moving = false;
            m->mode = IO_MODE_IDLE;
        }
    }
    if (b->cmd.active)
    {
        int idx = b->cmd.active_motor_idx;
        double moved = (idx >= 0) ? (b->motors[idx].pos_steps - b->motors[idx].start_steps) / b->motors[idx].steps_per_mm : 0.0;
        finish_port(&b->cmd, true, err_code, false, moved);
    }
    if (b->manual.active)
    {
        int idx = b->manual.active_motor_idx;
        double moved = (idx >= 0) ? (b->motors[idx].pos_steps - b->motors[idx].start_steps) / b->motors[idx].steps_per_mm : 0.0;
        finish_port(&b->manual, true, err_code, false, moved);
    }
    b->follow.active_motor_idx = -1;
}

static void handle_port_start(io_board_t* b, io_cmd_port_t* p, bool is_program)
{
    int gid = (int)llround(p->motor);
    int idx = find_motor_by_global_id(b, gid);
    if (idx < 0)
    {
        /* Not owned by this board: ignore on program port if multi-board, or error if single */
        finish_port(p, true, IO_ERR_NO_MOTOR, false, 0.0);
        return;
    }
    if (!b->enable)
    {
        finish_port(p, true, IO_ERR_GATED, false, 0.0);
        return;
    }
    if (b->abort)
    {
        finish_port(p, true, IO_ERR_ABORTED, false, 0.0);
        return;
    }
    if (!b->connected)
    {
        finish_port(p, true, IO_ERR_LINK, false, 0.0);
        return;
    }
    if (!is_program && b->cmd.active)
    {
        /* Program port owns the board */
        finish_port(p, true, IO_ERR_ABORTED, false, 0.0);
        return;
    }
    if (is_program && b->manual.active)
    {
        /* Program start preempts any manual move */
        int midx = b->manual.active_motor_idx;
        double moved = (midx >= 0) ? (b->motors[midx].pos_steps - b->motors[midx].start_steps) / b->motors[midx].steps_per_mm : 0.0;
        if (midx >= 0) send_pos_stop(b, &b->motors[midx], false);
        finish_port(&b->manual, true, IO_ERR_ABORTED, false, moved);
    }

    io_motor_t* m = &b->motors[idx];

    /* 5th-pass rule #4: a commanded move on a following motor ends follow first; no implicit resume */
    if (m->mode == IO_MODE_FOLLOW)
    {
        m->follow_inhibited = true;
        if (b->follow.active_motor_idx == idx) b->follow.active_motor_idx = -1;
    }

    int stop_mode = (int)llround(p->stop_mode);
    /* Level-triggered stop sensor check at start */
    if ((stop_mode == IO_STOP_ON_TRUE && m->stop_ext) ||
        (stop_mode == IO_STOP_ON_FALSE && !m->stop_ext))
    {
        m->mode = IO_MODE_IDLE;
        m->on_input = true;
        finish_port(p, false, IO_ERR_OK, true, 0.0);
        return;
    }

    int32_t delta = (int32_t)llround(p->distance * m->steps_per_mm);
    if (delta == 0 || p->speed <= 0.0)
    {
        m->mode = IO_MODE_IDLE;
        finish_port(p, false, IO_ERR_OK, false, 0.0);
        return;
    }

    m->start_steps = m->pos_steps;
    m->on_input = false;
    m->board_on_input = false;
    m->board_moving = true;
    m->moving = true;
    m->mode = IO_MODE_MOVE;

    p->done = false;
    p->pending_done = false;
    p->error = false;
    p->error_code = 0.0;
    p->on_sensor = false;
    p->moved = 0.0;
    p->active = true;
    p->active_motor_idx = idx;
    p->active_stop_mode = stop_mode;

    send_pos_target(b, m, m->pos_steps + delta, p->speed);
}

static void service_port(io_board_t* b, io_cmd_port_t* p, bool is_program)
{
    if (p->pending_done && !p->start)
    {
        p->done = true;
        p->pending_done = false;
    }

    bool rising = p->start && !p->prev_start;
    p->prev_start = p->start;

    if (rising)
    {
        handle_port_start(b, p, is_program);
    }

    if (p->active && p->active_motor_idx >= 0)
    {
        io_motor_t* m = &b->motors[p->active_motor_idx];
        /* External stop sensor (level-triggered) */
        if ((p->active_stop_mode == IO_STOP_ON_TRUE && m->stop_ext) ||
            (p->active_stop_mode == IO_STOP_ON_FALSE && !m->stop_ext))
        {
            send_pos_stop(b, m, true);
            m->board_moving = false;
            m->moving = false;
            m->on_input = true;
            m->mode = IO_MODE_IDLE;
            double moved = (m->pos_steps - m->start_steps) / m->steps_per_mm;
            finish_port(p, false, IO_ERR_OK, true, moved);
            return;
        }
        if (!m->board_moving)
        {
            m->moving = false;
            m->on_input = m->board_on_input;
            m->mode = IO_MODE_IDLE;
            double moved = (m->pos_steps - m->start_steps) / m->steps_per_mm;
            finish_port(p, false, IO_ERR_OK, m->board_on_input, moved);
        }
    }
}

static void service_follow(io_board_t* b)
{
    bool en = b->follow.enable && b->enable && !b->abort && b->connected;
    if (!b->follow.enable)
    {
        /* Clearing follow.enable clears inhibit so the next rising edge can follow again */
        for (int i = 0; i < b->motor_count; i++) b->motors[i].follow_inhibited = false;
    }

    if (!en)
    {
        if (b->follow.active_motor_idx >= 0)
        {
            io_motor_t* m = &b->motors[b->follow.active_motor_idx];
            if (m->mode == IO_MODE_FOLLOW)
            {
                if (b->connected) send_pos_stop(b, m, false);
                m->mode = IO_MODE_IDLE;
            }
            b->follow.active_motor_idx = -1;
        }
        b->follow.prev_enable = false;
        return;
    }

    int gid = (int)llround(b->follow.motor);
    int idx = find_motor_by_global_id(b, gid);
    if (idx < 0) return;

    io_motor_t* m = &b->motors[idx];
    if (m->mode == IO_MODE_MOVE || m->follow_inhibited) return;

    if (b->follow.active_motor_idx != idx)
    {
        if (b->follow.active_motor_idx >= 0)
        {
            io_motor_t* prev = &b->motors[b->follow.active_motor_idx];
            if (prev->mode == IO_MODE_FOLLOW)
            {
                send_pos_stop(b, prev, false);
                prev->mode = IO_MODE_IDLE;
            }
        }
        b->follow.active_motor_idx = idx;
        m->mode = IO_MODE_FOLLOW;
        m->follow_base_mm = m->position_mm - b->follow.target;
        b->follow.last_sent_target = b->follow.target;
    }

    double desired_mm = m->follow_base_mm + b->follow.target;
    int32_t target_steps = (int32_t)llround(desired_mm * m->steps_per_mm);
    if (fabs(b->follow.target - b->follow.last_sent_target) > 0.01)
    {
        b->follow.last_sent_target = b->follow.target;
        /* Follow speed generous enough to track extruder + trim smoothly */
        send_pos_target(b, m, target_steps, 50.0);
    }
    b->follow.prev_enable = true;
}

static void handle_rx_frame(io_board_t* b, uint32_t id, bool ext, uint8_t len, const uint8_t data[8], uint32_t now_ms)
{
    b->last_rx_ms = now_ms;

    if (ext && (id & CAN_EXTID_LSS_MASK) == CAN_EXTID_LSS_REPLY && len == 8)
    {
        if (b->proto_state == IO_PROTO_IDENTIFY)
        {
            memcpy(b->node_uuid, data, 6);
            b->proto_state = IO_PROTO_ASSIGN;
            uint8_t assign[8];
            assign[0] = LSS_ASSIGN;
            memcpy(&assign[1], b->node_uuid, 6);
            assign[7] = b->node_id;
            send_frame(b, CAN_ID_LSS, false, 8, assign);
            b->last_tx_ms = now_ms;
        }
        return;
    }

    if (ext) return;

    if (id == (uint32_t)(CAN_ID_HEARTBEAT + b->node_id) && len >= 1)
    {
        uint8_t st = data[0];
        if (b->proto_state == IO_PROTO_ASSIGN && st == NODE_STATE_PREOP)
        {
            b->proto_state = IO_PROTO_CFG_BEGIN;
            b->cfg_mod_idx = 0;
            b->cfg_checksum = 0;
            uint8_t d[8] = { CFG_BEGIN, (uint8_t)total_modules(b), 0, 0, 0, 0, 0, 0 };
            send_frame(b, CAN_ID_CONFIG + b->node_id, false, 8, d);
            b->last_tx_ms = now_ms;
        }
        else if (b->proto_state == IO_PROTO_RUNNING && st == NODE_STATE_UNASSIGNED)
        {
            /* Board rebooted */
            b->connected = false;
            b->proto_state = IO_PROTO_IDENTIFY;
        }
        return;
    }

    if (id == (uint32_t)(CAN_ID_CONFIG_REPLY + b->node_id) && len >= 3)
    {
        uint8_t cmd = data[0];
        uint8_t status = data[2];
        if (status != CFG_OK)
        {
            b->proto_state = IO_PROTO_IDENTIFY;
            b->connected = false;
            return;
        }
        if (cmd == CFG_BEGIN && b->proto_state == IO_PROTO_CFG_BEGIN)
        {
            if (total_modules(b) == 0)
            {
                b->proto_state = IO_PROTO_CFG_END;
                uint8_t d[8] = { CFG_END, 0, 0, 0, 0, 0, 0, 0 };
                send_frame(b, CAN_ID_CONFIG + b->node_id, false, 8, d);
            }
            else
            {
                b->proto_state = IO_PROTO_CFG_MODULE;
                b->cfg_mod_idx = 0;
                uint8_t rec[6];
                build_module_record(b, 0, rec);
                for (int k = 0; k < 6; k++) b->cfg_checksum = (uint16_t)(b->cfg_checksum + rec[k]);
                uint8_t d[8] = { CFG_MODULE, 0, rec[0], rec[1], rec[2], rec[3], rec[4], rec[5] };
                send_frame(b, CAN_ID_CONFIG + b->node_id, false, 8, d);
            }
            b->last_tx_ms = now_ms;
        }
        else if (cmd == CFG_MODULE && b->proto_state == IO_PROTO_CFG_MODULE)
        {
            b->cfg_mod_idx++;
            if (b->cfg_mod_idx < total_modules(b))
            {
                uint8_t rec[6];
                build_module_record(b, b->cfg_mod_idx, rec);
                for (int k = 0; k < 6; k++) b->cfg_checksum = (uint16_t)(b->cfg_checksum + rec[k]);
                uint8_t d[8] = { CFG_MODULE, (uint8_t)b->cfg_mod_idx, rec[0], rec[1], rec[2], rec[3], rec[4], rec[5] };
                send_frame(b, CAN_ID_CONFIG + b->node_id, false, 8, d);
            }
            else
            {
                b->proto_state = IO_PROTO_CFG_END;
                uint8_t d[8] = {
                    CFG_END, (uint8_t)total_modules(b),
                    (uint8_t)(b->cfg_checksum & 0xFFu), (uint8_t)((b->cfg_checksum >> 8) & 0xFFu),
                    0, 0, 0, 0
                };
                send_frame(b, CAN_ID_CONFIG + b->node_id, false, 8, d);
            }
            b->last_tx_ms = now_ms;
        }
        else if (cmd == CFG_END && b->proto_state == IO_PROTO_CFG_END)
        {
            b->proto_state = IO_PROTO_RUNNING;
            b->connected = true;
            send_command(b);
            b->last_cmd_ms = now_ms;
        }
        return;
    }

    if (id == (uint32_t)(CAN_ID_STATUS + b->node_id) && len >= 2)
    {
        uint16_t bits = (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
        for (int i = 0; i < b->input_count; i++)
        {
            b->inputs[i].value = ((bits >> b->inputs[i].bit) & 1u) != 0;
        }
        return;
    }

    if (id == (uint32_t)(CAN_ID_ANALOG + b->node_id) && len >= 2)
    {
        for (int i = 0; i < b->analog_count && (i * 2 + 1) < len; i++)
        {
            uint16_t raw = (uint16_t)(data[i * 2] | ((uint16_t)data[i * 2 + 1] << 8));
            b->analogs[i].value = (double)raw / 65535.0;
        }
        return;
    }

    if (id == (uint32_t)(CAN_ID_POS_STATUS + b->node_id) && len >= 5)
    {
        uint8_t idx = data[0] & 0x07u;
        if (idx < (uint8_t)b->motor_count)
        {
            io_motor_t* m = &b->motors[idx];
            int32_t pos = 0;
            memcpy(&pos, &data[1], 4);
            m->pos_steps = pos;
            m->position_mm = (double)pos / m->steps_per_mm;
            m->board_moving = (data[0] & POS_ST_MOVING) != 0;
            m->board_on_input = (data[0] & POS_ST_ON_INPUT) != 0;
            m->moving = m->board_moving;
        }
    }
}

void io_board_step(io_board_t* b, uint32_t now_ms)
{
    /* 1. Drain incoming SLIP frames */
    if (b->transport.read_bytes)
    {
        uint8_t buf[256];
        int n = b->transport.read_bytes(b->transport.ctx, buf, sizeof(buf));
        serialFrameDecoder_t dec;
        memcpy(dec.buf, b->dec_buf, sizeof(dec.buf));
        dec.pos = b->dec_pos;
        dec.esc = b->dec_esc;
        dec.overflow = b->dec_overflow;
        dec.errors = 0;
        for (int i = 0; i < n; i++)
        {
            uint32_t id = 0;
            bool ext = false;
            uint8_t len = 0;
            uint8_t data[8] = { 0 };
            if (serialFrameDecoderFeed(&dec, buf[i], &id, &ext, &len, data))
            {
                handle_rx_frame(b, id, ext, len, data, now_ms);
            }
        }
        memcpy(b->dec_buf, dec.buf, sizeof(dec.buf));
        b->dec_pos = dec.pos;
        b->dec_esc = dec.esc;
        b->dec_overflow = dec.overflow;
    }

    /* 2. Protocol state machine / link watchdog */
    if (b->proto_state != IO_PROTO_RUNNING)
    {
        if ((now_ms - b->last_tx_ms) >= IO_RETRY_MS || b->last_tx_ms == 0)
        {
            if (b->proto_state == IO_PROTO_IDENTIFY)
            {
                uint8_t d[8] = { LSS_IDENTIFY, 0, 0, 0, 0, 0, 0, 0 };
                send_frame(b, CAN_ID_LSS, false, 8, d);
            }
            else if (b->proto_state == IO_PROTO_ASSIGN)
            {
                uint8_t assign[8];
                assign[0] = LSS_ASSIGN;
                memcpy(&assign[1], b->node_uuid, 6);
                assign[7] = b->node_id;
                send_frame(b, CAN_ID_LSS, false, 8, assign);
            }
            else
            {
                b->proto_state = IO_PROTO_IDENTIFY;
            }
            b->last_tx_ms = now_ms;
        }
    }
    else
    {
        if ((now_ms - b->last_rx_ms) > IO_LINK_TIMEOUT_MS)
        {
            b->connected = false;
            b->proto_state = IO_PROTO_IDENTIFY;
            for (int i = 0; i < b->input_count; i++) b->inputs[i].value = false;
            abort_all_motors(b, IO_ERR_LINK, true);
        }
        else if ((now_ms - b->last_cmd_ms) >= IO_COMMAND_MS)
        {
            send_command(b);
            b->last_cmd_ms = now_ms;
        }
    }

    /* 3. E-stop gate and abort edge */
    if (!b->enable && b->prev_enable)
    {
        abort_all_motors(b, IO_ERR_GATED, true);
        if (b->connected) send_command(b);
    }
    b->prev_enable = b->enable;

    if (b->abort && !b->prev_abort)
    {
        abort_all_motors(b, IO_ERR_ABORTED, false);
    }
    b->prev_abort = b->abort;

    /* 4. Service program command port, manual command port, and feed-assist follow */
    service_port(b, &b->cmd, true);
    service_port(b, &b->manual, false);
    service_follow(b);
}
