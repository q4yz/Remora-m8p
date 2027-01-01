/*
 * io-board — LinuxCNC userspace HAL component for a generic USB serial
 * Remora IO board (REMORA_SERIAL_NODE).
 *
 *   loadusr -Wn io-<name> io-board --name=<name> --serial=/dev/ttyUSB0 \
 *       [--baud=250000] [--period=10] [--sim] \
 *       --input=pa5=PA_5:2 --output=pb4=PB_4:0 --analog=pc5=PC_5 \
 *       --motor=ams-slot-0=PC_2,PB_9,PC_3:0:0:145.45:500
 *
 * Build on target (install_hal_components.sh):
 *   gcc -std=gnu99 -DULAPI -O2 -Wall -I/usr/include/linuxcnc \
 *       -I../../Firmware/FirmwareSource/Remora-OS6/drivers/can \
 *       -o io-board io-board.c io_board_core.c io_board_sim.c \
 *       -llinuxcnchal -lm
 */

#define _POSIX_C_SOURCE 200809L
#ifndef ULAPI
#define ULAPI                       /* hal.h: a userspace component */
#endif

#include "io_board_core.h"

#include <asm/termbits.h>            /* termios2: any baud rate; not together with <termios.h> */
#include <errno.h>
#include <fcntl.h>
#include <hal.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig)
{
    (void)sig;
    g_stop = 1;
}

static uint32_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000));
}

typedef struct
{
    int fd;
} serial_ctx_t;

static void serial_close_port(serial_ctx_t* s)
{
    if (s->fd >= 0) close(s->fd);
    s->fd = -1;
}

static int serial_open_port(const char* dev, int baud)
{
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) return -1;
    struct termios2 t;
    memset(&t, 0, sizeof(t));
    if (ioctl(fd, TCGETS2, &t) != 0) { close(fd); return -1; }
    t.c_cflag = CS8 | CREAD | CLOCAL | BOTHER;
    t.c_iflag = IGNPAR;
    t.c_oflag = 0;
    t.c_lflag = 0;
    t.c_ispeed = (speed_t)baud;
    t.c_ospeed = (speed_t)baud;
    t.c_cc[VMIN] = 1;               /* with O_NONBLOCK: EAGAIN without data, 0 only when it hung up */
    t.c_cc[VTIME] = 0;
    if (ioctl(fd, TCSETSF2, &t) != 0) { close(fd); return -1; }
    return fd;
}

static int serial_write_cb(void* ctx, const uint8_t* buf, size_t len)
{
    serial_ctx_t* s = (serial_ctx_t*)ctx;
    if (s->fd < 0) return -1;
    ssize_t r = write(s->fd, buf, len);
    return (r < 0) ? -1 : (int)r;   /* a port that is gone: the next read closes it */
}

static int serial_read_cb(void* ctx, uint8_t* buf, size_t max_len)
{
    serial_ctx_t* s = (serial_ctx_t*)ctx;
    if (s->fd < 0) return 0;
    ssize_t r = read(s->fd, buf, max_len);
    if (r > 0) return (int)r;
    if (r < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return 0;
    serial_close_port(s);           /* unplugged: main() opens it again */
    return -1;
}

static char g_comp_name[64];

static void log_line(const char* text)
{
    fprintf(stderr, "%s: %s\n", g_comp_name, text);
    fflush(stderr);
}

typedef struct
{
    hal_bit_t*   start;
    hal_float_t* motor;
    hal_float_t* distance;
    hal_float_t* speed;
    hal_float_t* stop_mode;
    hal_bit_t*   done;
    hal_bit_t*   error;
    hal_bit_t*   on_sensor;
    hal_float_t* moved;
    hal_float_t* error_code;
} hal_cmd_port_t;

typedef struct
{
    hal_bit_t*   connected;
    hal_u32_t*   rx_errors;
    hal_u32_t*   firmware;
    hal_bit_t*   enable;
    hal_bit_t*   abort;

    hal_bit_t*   inputs[IO_MAX_INPUTS];
    hal_bit_t*   outputs[IO_MAX_OUTPUTS];
    hal_float_t* analogs[IO_MAX_ANALOGS];

    hal_float_t* motor_pos[IO_MAX_MOTORS];
    hal_bit_t*   motor_moving[IO_MAX_MOTORS];
    hal_bit_t*   motor_on_input[IO_MAX_MOTORS];
    hal_s32_t*   motor_mode[IO_MAX_MOTORS];
    hal_bit_t*   motor_stop_ext[IO_MAX_MOTORS];

    hal_cmd_port_t cmd;
    hal_cmd_port_t manual;

    hal_bit_t*   follow_enable;
    hal_float_t* follow_motor;
    hal_float_t* follow_target;
} hal_pins_t;

static int export_cmd_port(int comp_id, const char* comp, const char* prefix, hal_cmd_port_t* hp)
{
    int r = 0;
    r |= hal_pin_bit_newf(HAL_IN, &hp->start, comp_id, "%s.%s.start", comp, prefix);
    r |= hal_pin_float_newf(HAL_IN, &hp->motor, comp_id, "%s.%s.motor", comp, prefix);
    r |= hal_pin_float_newf(HAL_IN, &hp->distance, comp_id, "%s.%s.distance", comp, prefix);
    r |= hal_pin_float_newf(HAL_IN, &hp->speed, comp_id, "%s.%s.speed", comp, prefix);
    r |= hal_pin_float_newf(HAL_IN, &hp->stop_mode, comp_id, "%s.%s.stop-mode", comp, prefix);
    r |= hal_pin_bit_newf(HAL_OUT, &hp->done, comp_id, "%s.%s.done", comp, prefix);
    r |= hal_pin_bit_newf(HAL_OUT, &hp->error, comp_id, "%s.%s.error", comp, prefix);
    r |= hal_pin_bit_newf(HAL_OUT, &hp->on_sensor, comp_id, "%s.%s.on-sensor", comp, prefix);
    r |= hal_pin_float_newf(HAL_OUT, &hp->moved, comp_id, "%s.%s.moved", comp, prefix);
    r |= hal_pin_float_newf(HAL_OUT, &hp->error_code, comp_id, "%s.%s.error-code", comp, prefix);
    if (r == 0) *hp->done = 1;
    return r;
}

static void sync_cmd_in(const hal_cmd_port_t* hp, io_cmd_port_t* p)
{
    p->start = *hp->start != 0;
    p->motor = *hp->motor;
    p->distance = *hp->distance;
    p->speed = *hp->speed;
    p->stop_mode = *hp->stop_mode;
}

static void sync_cmd_out(const io_cmd_port_t* p, hal_cmd_port_t* hp)
{
    *hp->done = p->done ? 1 : 0;
    *hp->error = p->error ? 1 : 0;
    *hp->on_sensor = p->on_sensor ? 1 : 0;
    *hp->moved = p->moved;
    *hp->error_code = p->error_code;
}

int main(int argc, char** argv)
{
    io_board_t board;
    io_board_init(&board);
    if (!io_board_parse_args(&board, argc, argv))
    {
        fprintf(stderr, "io-board: invalid arguments\n");
        return 2;
    }

    char* comp_name = g_comp_name;
    snprintf(comp_name, sizeof(g_comp_name), "io-%s", board.board_name);
    for (char* p = comp_name; *p; p++) if (*p == '_') *p = '-';

    int comp_id = hal_init(comp_name);
    if (comp_id < 0)
    {
        fprintf(stderr, "%s: hal_init failed\n", comp_name);
        return 1;
    }

    hal_pins_t* hp = (hal_pins_t*)hal_malloc(sizeof(hal_pins_t));
    if (!hp) { hal_exit(comp_id); return 1; }
    memset(hp, 0, sizeof(*hp));

    int r = 0;
    r |= hal_pin_bit_newf(HAL_OUT, &hp->connected, comp_id, "%s.connected", comp_name);
    r |= hal_pin_u32_newf(HAL_OUT, &hp->rx_errors, comp_id, "%s.rx-errors", comp_name);
    r |= hal_pin_u32_newf(HAL_OUT, &hp->firmware, comp_id, "%s.firmware", comp_name);
    r |= hal_pin_bit_newf(HAL_IN, &hp->enable, comp_id, "%s.enable", comp_name);
    r |= hal_pin_bit_newf(HAL_IN, &hp->abort, comp_id, "%s.abort", comp_name);
    for (int i = 0; i < board.input_count; i++)
        r |= hal_pin_bit_newf(HAL_OUT, &hp->inputs[i], comp_id, "%s.%s.in", comp_name, board.inputs[i].name);
    for (int i = 0; i < board.output_count; i++)
        r |= hal_pin_bit_newf(HAL_IN, &hp->outputs[i], comp_id, "%s.%s.out", comp_name, board.outputs[i].name);
    for (int i = 0; i < board.analog_count; i++)
        r |= hal_pin_float_newf(HAL_OUT, &hp->analogs[i], comp_id, "%s.analog.%s", comp_name, board.analogs[i].name);
    for (int i = 0; i < board.motor_count; i++)
    {
        const char* mn = board.motors[i].name;
        r |= hal_pin_float_newf(HAL_OUT, &hp->motor_pos[i], comp_id, "%s.%s.position", comp_name, mn);
        r |= hal_pin_bit_newf(HAL_OUT, &hp->motor_moving[i], comp_id, "%s.%s.moving", comp_name, mn);
        r |= hal_pin_bit_newf(HAL_OUT, &hp->motor_on_input[i], comp_id, "%s.%s.on-input", comp_name, mn);
        r |= hal_pin_s32_newf(HAL_OUT, &hp->motor_mode[i], comp_id, "%s.%s.mode", comp_name, mn);
        r |= hal_pin_bit_newf(HAL_IN, &hp->motor_stop_ext[i], comp_id, "%s.%s.stop-ext", comp_name, mn);
    }
    if (board.motor_count > 0)
    {
        r |= export_cmd_port(comp_id, comp_name, "cmd", &hp->cmd);
        r |= export_cmd_port(comp_id, comp_name, "manual", &hp->manual);
        r |= hal_pin_bit_newf(HAL_IN, &hp->follow_enable, comp_id, "%s.follow.enable", comp_name);
        r |= hal_pin_float_newf(HAL_IN, &hp->follow_motor, comp_id, "%s.follow.motor", comp_name);
        r |= hal_pin_float_newf(HAL_IN, &hp->follow_target, comp_id, "%s.follow.target", comp_name);
    }
    if (r != 0)
    {
        fprintf(stderr, "%s: failed to export HAL pins\n", comp_name);
        hal_exit(comp_id);
        return 1;
    }

    *hp->enable = 1;
    hal_ready(comp_id);

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    board.log = log_line;

    io_sim_t* sim = NULL;
    serial_ctx_t ser = { -1 };
    if (board.use_sim || !board.serial_dev[0])
    {
        sim = io_sim_create();
        io_sim_attach(sim, &board.transport);
    }
    else
    {
        board.transport.ctx = &ser;
        board.transport.write_bytes = serial_write_cb;
        board.transport.read_bytes = serial_read_cb;
    }

    bool open_failed = false;
    uint32_t last_open = monotonic_ms() - 1000u;
    struct timespec sleep_ts = { 0, (long)board.period_ms * 1000000L };

    while (!g_stop)
    {
        uint32_t now = monotonic_ms();

        if (!sim && ser.fd < 0 && (now - last_open) >= 200u)
        {
            last_open = now;
            ser.fd = serial_open_port(board.serial_dev, board.baud_rate);
            if (ser.fd >= 0)
            {
                open_failed = false;
                fprintf(stderr, "%s: %s open, %d baud\n", comp_name, board.serial_dev, board.baud_rate);
            }
            else if (!open_failed)
            {
                open_failed = true;
                fprintf(stderr, "%s: cannot open %s: %s, trying again\n", comp_name, board.serial_dev, strerror(errno));
            }
        }

        board.enable = *hp->enable != 0;
        board.abort = *hp->abort != 0;
        for (int i = 0; i < board.output_count; i++) board.outputs[i].value = *hp->outputs[i] != 0;
        for (int i = 0; i < board.motor_count; i++) board.motors[i].stop_ext = *hp->motor_stop_ext[i] != 0;
        if (board.motor_count > 0)
        {
            sync_cmd_in(&hp->cmd, &board.cmd);
            sync_cmd_in(&hp->manual, &board.manual);
            board.follow.enable = *hp->follow_enable != 0;
            board.follow.motor = *hp->follow_motor;
            board.follow.target = *hp->follow_target;
        }

        if (sim) io_sim_tick(sim, now);
        io_board_step(&board, now);

        *hp->connected = board.connected ? 1 : 0;
        *hp->rx_errors = board.rx_errors;
        *hp->firmware = board.firmware;
        for (int i = 0; i < board.input_count; i++) *hp->inputs[i] = board.inputs[i].value ? 1 : 0;
        for (int i = 0; i < board.analog_count; i++) *hp->analogs[i] = board.analogs[i].value;
        for (int i = 0; i < board.motor_count; i++)
        {
            *hp->motor_pos[i] = board.motors[i].position_mm;
            *hp->motor_moving[i] = board.motors[i].moving ? 1 : 0;
            *hp->motor_on_input[i] = board.motors[i].on_input ? 1 : 0;
            *hp->motor_mode[i] = board.motors[i].mode;
        }
        if (board.motor_count > 0)
        {
            sync_cmd_out(&board.cmd, &hp->cmd);
            sync_cmd_out(&board.manual, &hp->manual);
        }

        nanosleep(&sleep_ts, NULL);
    }

    if (sim) io_sim_destroy(sim);
    serial_close_port(&ser);
    hal_exit(comp_id);
    return 0;
}
