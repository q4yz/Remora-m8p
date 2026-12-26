#ifndef IO_BOARD_CORE_H
#define IO_BOARD_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define IO_MAX_INPUTS   16
#define IO_MAX_OUTPUTS  8
#define IO_MAX_ANALOGS  4
#define IO_MAX_MOTORS   8
#define IO_NAME_MAX     48
#define IO_MAX_OTHERS   32

/* Fixed error codes matching LinuxCNC_UI core/motion_io.py */
#define IO_ERR_OK       0
#define IO_ERR_NO_MOTOR 1
#define IO_ERR_GATED    2
#define IO_ERR_ABORTED  3
#define IO_ERR_LINK     4       /* also: a wait that timed out */
#define IO_ERR_BUSY     5       /* the motor still runs another move */

/* Stop modes matching core/motion_io.py */
#define IO_STOP_NONE     0
#define IO_STOP_ON_TRUE  1
#define IO_STOP_ON_FALSE 2

/* What the program port does: the tens of its stop-mode (io_move_start.ngc, _wait, _stop).
 * WAIT: speed is the timeout in s, distance 0. */
#define IO_OP_MOVE       0      /* move, done when it is over */
#define IO_OP_START      1      /* start the move, done when it is accepted */
#define IO_OP_WAIT       2      /* done when the motor's move is over, with its result */
#define IO_OP_STOP       3      /* stop the motor, done when it stands */

/* Motor modes (reported on <motor>.mode) */
#define IO_MODE_IDLE    0
#define IO_MODE_MOVE    1
#define IO_MODE_FOLLOW  2

typedef struct
{
    char     name[IO_NAME_MAX];
    uint8_t  pin;
    uint8_t  flags;     /* bit0=invert, bits1..2=pullup(1)/pulldown(2) */
    uint8_t  bit;
    bool     value;     /* HAL out */
} io_input_t;

typedef struct
{
    char     name[IO_NAME_MAX];
    uint8_t  pin;
    uint8_t  flags;     /* bit0=invert */
    uint8_t  bit;
    bool     value;     /* HAL in */
} io_output_t;

typedef struct
{
    char     name[IO_NAME_MAX];
    uint8_t  pin;
    uint8_t  index;
    double   value;     /* HAL out (0..1) */
} io_analog_t;

/* who started a motor's move */
enum { IO_OWNER_NONE = 0, IO_OWNER_CMD, IO_OWNER_MANUAL, IO_OWNER_START };

typedef struct
{
    char     name[IO_NAME_MAX];
    uint8_t  step_pin;
    uint8_t  dir_pin;
    uint8_t  enable_pin;
    uint8_t  flags;     /* bit0=dir_inv, bit1=en_high */
    uint8_t  local_idx;
    int      global_id;
    double   steps_per_mm;
    double   accel_mm_s2;

    /* HAL pins */
    double   position_mm;   /* out */
    bool     moving;        /* out */
    bool     on_input;      /* out */
    int32_t  mode;          /* out: IO_MODE_* */
    bool     stop_ext;      /* in */

    /* Internal state */
    int32_t  pos_steps;
    int32_t  start_steps;
    int32_t  target_steps;      /* of the running move: it is over when the board stands there */
    double   target_speed;
    uint32_t cmd_ms;            /* last target / stop sent */
    int      cmd_tries;
    int      owner;             /* of the running move: IO_OWNER_* */
    int      stop_mode;
    bool     halting;           /* ends when the motor stands, wherever that is */
    bool     res_error;         /* result of the last move */
    int      res_code;
    bool     res_on_sensor;
    double   res_moved;
    bool     stopping;          /* a stop was sent, the board still reports it moving */
    bool     stop_hard;
    bool     board_moving;
    bool     board_on_input;
    bool     follow_inhibited; /* set when a move preempts follow; cleared when follow.enable drops */
    double   follow_base_mm;
} io_motor_t;

typedef struct
{
    /* HAL inputs */
    bool     start;
    double   motor;
    double   distance;
    double   speed;
    double   stop_mode;

    /* HAL outputs */
    bool     done;
    bool     error;
    bool     on_sensor;
    double   moved;
    double   error_code;

    /* Internal handshake state */
    bool     prev_start;
    bool     active;            /* waits for active_motor_idx's move */
    bool     pending_done;
    int      active_motor_idx;
    bool     has_deadline;      /* IO_OP_WAIT */
    uint32_t deadline_ms;
} io_cmd_port_t;

typedef struct
{
    bool     enable;
    double   motor;
    double   target;

    bool     prev_enable;
    int      active_motor_idx;
    double   last_sent_target;
} io_follow_port_t;

/* Transport callback: exchanges SLIP-encoded bytes with serial port or simulator. */
typedef struct io_transport
{
    void*  ctx;
    int  (*write_bytes)(void* ctx, const uint8_t* buf, size_t len);
    int  (*read_bytes)(void* ctx, uint8_t* buf, size_t max_len);   /* < 0: the port is gone */
} io_transport_t;

typedef enum
{
    IO_PROTO_IDENTIFY = 0,
    IO_PROTO_ASSIGN,
    IO_PROTO_CFG_BEGIN,
    IO_PROTO_CFG_MODULE,
    IO_PROTO_CFG_END,
    IO_PROTO_RUNNING,
} io_proto_state_t;

typedef struct
{
    char     board_name[IO_NAME_MAX];
    char     serial_dev[256];
    int      baud_rate;
    int      period_ms;
    bool     use_sim;

    io_input_t  inputs[IO_MAX_INPUTS];
    int         input_count;
    io_output_t outputs[IO_MAX_OUTPUTS];
    int         output_count;
    io_analog_t analogs[IO_MAX_ANALOGS];
    int         analog_count;
    io_motor_t  motors[IO_MAX_MOTORS];
    int         motor_count;
    int         others[IO_MAX_OTHERS];  /* motors on other boards: their commands are not ours */
    int         other_count;
    bool        others_all;             /* every number that is not ours */

    /* Top-level HAL pins */
    bool     connected;     /* out: the node reports RUNNING */
    uint32_t rx_errors;     /* out: frames the node received damaged, since its reset */
    uint32_t firmware;      /* out: the node's git commit (first 8 digits), 0: unknown */
    bool     enable;        /* in (E-stop gate) */
    bool     abort;         /* in */

    io_cmd_port_t    cmd;
    io_cmd_port_t    manual;
    io_follow_port_t follow;

    /* Protocol state */
    io_proto_state_t proto_state;
    uint8_t  node_uuid[6];
    uint8_t  node_id;
    int      cfg_mod_idx;
    int      cfg_tries;     /* repeats of the current CONFIG frame */
    uint32_t hold_ms;       /* the node refused the configuration: wait this long */
    uint8_t  cfg_error;     /* the refusal last logged */
    uint32_t last_run_ms;   /* last heartbeat with state RUNNING */
    int      info_tries;    /* COMMANDs since the connect, -1: answered */
    bool     version_logged;
    bool     firmware_logged;
    uint32_t last_tx_ms;
    uint32_t last_rx_ms;
    uint32_t last_cmd_ms;
    bool     prev_abort;
    bool     prev_enable;

    /* Wire decoder */
    uint8_t  dec_buf[16];
    uint8_t  dec_pos;
    bool     dec_esc;
    bool     dec_overflow;

    io_transport_t transport;
    void   (*log)(const char* text);    /* one line, may be NULL */
} io_board_t;

#ifdef __cplusplus
extern "C" {
#endif
void io_board_init(io_board_t* b);
bool io_board_parse_pin(const char* s, uint8_t* out_pin);
bool io_board_parse_args(io_board_t* b, int argc, char** argv);
void io_board_step(io_board_t* b, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

/* Protocol-level simulator (io_board_sim.c) */
typedef struct io_sim io_sim_t;
io_sim_t* io_sim_create(void);
void      io_sim_destroy(io_sim_t* sim);
void      io_sim_attach(io_sim_t* sim, io_transport_t* tr);
void      io_sim_tick(io_sim_t* sim, uint32_t now_ms);
void      io_sim_set_input(io_sim_t* sim, int bit, bool level);
void      io_sim_set_analog(io_sim_t* sim, int idx, uint16_t raw_u16);
uint16_t  io_sim_get_outputs(const io_sim_t* sim);

#endif
