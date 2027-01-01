#include "io_board_core.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static int fails = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); fails++; } \
} while (0)

static void advance(io_board_t* b, io_sim_t* sim, uint32_t* now_ms, int steps, uint32_t dt_ms)
{
    for (int i = 0; i < steps; i++)
    {
        *now_ms += dt_ms;
        io_sim_tick(sim, *now_ms);
        io_board_step(b, *now_ms);
    }
}

/* one call of the NGC subs: start until acknowledged, then until done or for `steps` */
static void call(io_board_t* b, io_sim_t* sim, uint32_t* now, double motor, double distance, double speed,
                 int stop_mode, int steps)
{
    b->cmd.motor = motor;
    b->cmd.distance = distance;
    b->cmd.speed = speed;
    b->cmd.stop_mode = stop_mode;
    b->cmd.start = true;
    advance(b, sim, now, 1, 10);
    CHECK(!b->cmd.done, "every command is acknowledged");
    b->cmd.start = false;
    advance(b, sim, now, 1, 10);
    while (!b->cmd.done && steps--) advance(b, sim, now, 1, 10);
}
#define RESULT(err, code) (b.cmd.done && b.cmd.error == (err) && (int)b.cmd.error_code == (code))

int main(void)
{
    io_board_t b;
    io_board_init(&b);
    char* argv[] = {
        "io-board",
        "--name=board1",
        "--sim",
        "--input=pa5=PA_5:2",
        "--output=pb4=PB_4:0",
        "--analog=pc5=PC_5",
        "--motor=feeder-0=PC_2,PB_9,PC_3:0:0:100:500",
        "--motor=io-stepper-rewind=PB_6,PB_5,PC_3:0:10:6.4:500",
        "--others=4,11",
    };
    CHECK(io_board_parse_args(&b, 9, argv), "parse CLI args");
    CHECK(b.input_count == 1 && b.output_count == 1 && b.analog_count == 1 && b.motor_count == 2, "counts");

    io_sim_t* sim = io_sim_create();
    io_sim_attach(sim, &b.transport);

    uint32_t now = 100;
    /* 1. Protocol handshake: LSS IDENTIFY -> ASSIGN -> CFG_BEGIN/MODULE/END -> RUNNING */
    advance(&b, sim, &now, 20, 10);
    CHECK(b.connected == true, "board connected after LSS + CONFIG handshake");

    /* 2. Digital input, digital output, analog input */
    io_sim_set_input(sim, 0, true);
    io_sim_set_analog(sim, 0, 32768);
    b.outputs[0].value = true;
    advance(&b, sim, &now, 5, 10);
    CHECK(b.inputs[0].value == true, "digital input reads true");
    CHECK((io_sim_get_outputs(sim) & 1u) == 1u, "digital output reaches board");
    CHECK(fabs(b.analogs[0].value - 0.5) < 0.01, "analog input reads ~0.5");

    /* 3. Program move with level-ack handshake */
    b.cmd.motor = 0.0;
    b.cmd.distance = 10.0;
    b.cmd.speed = 50.0;
    b.cmd.stop_mode = IO_STOP_NONE;
    b.cmd.start = true;
    advance(&b, sim, &now, 2, 10);
    CHECK(b.cmd.done == false, "ack: cmd.done goes low on start");
    CHECK(b.motors[0].mode == IO_MODE_MOVE, "motor mode is MOVE");
    b.cmd.start = false;
    advance(&b, sim, &now, 40, 10);
    CHECK(b.cmd.done == true, "cmd.done goes high when move finishes");
    CHECK(b.cmd.error == false, "no error");
    CHECK(fabs(b.cmd.moved - 10.0) < 0.1, "moved ~10 mm");
    CHECK(b.motors[0].mode == IO_MODE_IDLE, "motor mode back to IDLE");

    /* 4. Instant completion (level-triggered stop-ext already TRUE) holds done=false until start clears */
    b.motors[0].stop_ext = true;
    b.cmd.distance = 20.0;
    b.cmd.stop_mode = IO_STOP_ON_TRUE;
    b.cmd.start = true;
    advance(&b, sim, &now, 2, 10);
    CHECK(b.cmd.done == false, "race fix: done stays false while start is still high");
    CHECK(b.cmd.on_sensor == true, "on_sensor is true");
    CHECK(fabs(b.cmd.moved - 0.0) < 1e-6, "moved is 0 when already on sensor");
    b.cmd.start = false;
    advance(&b, sim, &now, 1, 10);
    CHECK(b.cmd.done == true, "done goes true once start clears");
    b.motors[0].stop_ext = false;

    /* 5. E-stop gate refuses start with ERR_GATED */
    b.enable = false;
    advance(&b, sim, &now, 1, 10);
    b.cmd.distance = 5.0;
    b.cmd.stop_mode = IO_STOP_NONE;
    b.cmd.start = true;
    advance(&b, sim, &now, 1, 10);
    CHECK(b.cmd.error == true && (int)b.cmd.error_code == IO_ERR_GATED, "E-stop gate returns ERR_GATED");
    b.cmd.start = false;
    b.enable = true;
    advance(&b, sim, &now, 2, 10);

    /* 6. Follow mode preempted by commanded move: mode 2 -> 1 -> 0, no implicit resume */
    b.follow.motor = 0.0;
    b.follow.target = 0.0;
    b.follow.enable = true;
    advance(&b, sim, &now, 2, 10);
    CHECK(b.motors[0].mode == IO_MODE_FOLLOW, "motor enters FOLLOW mode");

    b.follow.target = 5.0;
    advance(&b, sim, &now, 20, 10);
    CHECK(b.motors[0].position_mm > 12.0, "follow advances motor position");

    /* Start a commanded move while follow.enable is still TRUE */
    b.cmd.distance = 2.0;
    b.cmd.speed = 50.0;
    b.cmd.start = true;
    advance(&b, sim, &now, 1, 10);
    CHECK(b.motors[0].mode == IO_MODE_MOVE, "commanded move ends FOLLOW (mode=MOVE)");
    b.cmd.start = false;
    advance(&b, sim, &now, 20, 10);
    CHECK(b.cmd.done == true && b.motors[0].mode == IO_MODE_IDLE, "no implicit resume back to FOLLOW");

    /* Cycling follow.enable 0 -> 1 allows FOLLOW again */
    b.follow.enable = false;
    advance(&b, sim, &now, 1, 10);
    b.follow.enable = true;
    advance(&b, sim, &now, 1, 10);
    CHECK(b.motors[0].mode == IO_MODE_FOLLOW, "FOLLOW resumes only after enable cycles");

    /* 7. Program start preempts an active manual move */
    b.follow.enable = false;
    advance(&b, sim, &now, 1, 10);
    b.manual.motor = 0.0;
    b.manual.distance = 50.0;
    b.manual.speed = 20.0;
    b.manual.stop_mode = IO_STOP_NONE;
    b.manual.start = true;
    advance(&b, sim, &now, 2, 10);
    b.manual.start = false;
    CHECK(b.manual.done == false, "manual move active");

    b.cmd.distance = 1.0;
    b.cmd.speed = 50.0;
    b.cmd.start = true;
    advance(&b, sim, &now, 1, 10);
    CHECK(b.manual.done == true && b.manual.error == true && (int)b.manual.error_code == IO_ERR_ABORTED,
          "program start aborts manual move");
    b.cmd.start = false;
    advance(&b, sim, &now, 10, 10);
    CHECK(b.cmd.done == true && b.cmd.error == false, "program move completes cleanly");

    /* 8. A started move runs beside a program move on another motor, each with its own result */
    const io_motor_t* rewind = &b.motors[1];
    call(&b, sim, &now, 10, 100, 50, 10, 2);
    CHECK(RESULT(false, IO_ERR_OK) && rewind->mode == IO_MODE_MOVE, "start returns while the motor runs");
    call(&b, sim, &now, 0, -20, 50, 0, 100);
    CHECK(RESULT(false, IO_ERR_OK) && fabs(b.cmd.moved + 20) < 0.1, "io_move reports its own motor");
    CHECK(rewind->mode == IO_MODE_MOVE && rewind->moving, "and leaves the started one running");
    call(&b, sim, &now, 10, 5, 50, 10, 2);
    CHECK(RESULT(true, IO_ERR_BUSY), "a second start is refused");
    call(&b, sim, &now, 10, 5, 50, 0, 2);
    CHECK(RESULT(true, IO_ERR_BUSY), "a move on it too");
    call(&b, sim, &now, 10, 0, 0.1, 20, 100);
    CHECK(RESULT(true, IO_ERR_LINK) && b.cmd.moved > 1 && rewind->mode == IO_MODE_MOVE, "a wait times out, the motor runs on");
    call(&b, sim, &now, 10, 0, 10, 20, 500);
    CHECK(RESULT(false, IO_ERR_OK) && fabs(b.cmd.moved - 100) < 0.2, "wait returns the whole length");
    call(&b, sim, &now, 10, 0, 10, 20, 2);
    CHECK(RESULT(false, IO_ERR_OK) && fabs(b.cmd.moved - 100) < 0.2, "a second wait too");

    /* 9. Feed-follow and a started move */
    b.follow.enable = true;
    advance(&b, sim, &now, 2, 10);
    call(&b, sim, &now, 10, 100, 50, 10, 2);
    b.follow.target += 5;
    advance(&b, sim, &now, 20, 10);
    CHECK(b.motors[0].mode == IO_MODE_FOLLOW && rewind->mode == IO_MODE_MOVE, "follow and a started move, both run");

    /* 10. Stop: that motor only */
    call(&b, sim, &now, 10, 0, 0, 30, 50);
    CHECK(RESULT(false, IO_ERR_OK) && b.cmd.moved > 1 && b.cmd.moved < 99 && !rewind->moving, "stop reports the length");
    CHECK(b.motors[0].mode == IO_MODE_FOLLOW, "the other motor follows on");
    call(&b, sim, &now, 10, 0, 0, 30, 2);
    CHECK(RESULT(false, IO_ERR_OK), "stopping a standing motor is no error");
    b.follow.enable = false;
    advance(&b, sim, &now, 1, 10);

    /* 11. The stop sensor ends a started move */
    call(&b, sim, &now, 10, 100, 50, 11, 2);
    advance(&b, sim, &now, 20, 10);
    b.motors[1].stop_ext = true;
    advance(&b, sim, &now, 2, 10);
    b.motors[1].stop_ext = false;
    call(&b, sim, &now, 10, 0, 10, 20, 2);
    CHECK(RESULT(false, IO_ERR_OK) && b.cmd.on_sensor && b.cmd.moved > 1 && b.cmd.moved < 99, "ends at the sensor");

    /* 12. Abort and E-stop reach a started move, also while waiting for it */
    for (int estop = 0; estop < 2; estop++)
    {
        call(&b, sim, &now, 10, 100, 50, 10, 2);
        call(&b, sim, &now, 10, 0, 100, 20, 5);
        CHECK(!b.cmd.done, "waiting");
        if (estop) b.enable = false; else b.abort = true;
        advance(&b, sim, &now, 2, 10);
        CHECK(RESULT(true, estop ? IO_ERR_GATED : IO_ERR_ABORTED) && !rewind->moving, "abort / E-stop ends it");
        call(&b, sim, &now, 10, 100, 50, 10, 2);
        CHECK(b.cmd.error && rewind->mode == IO_MODE_IDLE, "no start until it is over");
        b.enable = true;
        b.abort = false;
        advance(&b, sim, &now, 2, 10);
    }

    /* 13. The other boards' motors are theirs, an unknown one is an error */
    call(&b, sim, &now, 11, 5, 50, 0, 2);
    CHECK(RESULT(false, IO_ERR_OK) && b.cmd.moved == 0, "acknowledged without a result");
    call(&b, sim, &now, 7, 5, 50, 0, 2);
    CHECK(RESULT(true, IO_ERR_NO_MOTOR), "nobody has motor 7");

    /* 14. A manual move is refused on a motor that a started move runs */
    call(&b, sim, &now, 10, 50, 50, 10, 2);
    b.manual.motor = 10;
    b.manual.distance = 5;
    b.manual.start = true;
    advance(&b, sim, &now, 1, 10);
    b.manual.start = false;
    CHECK(b.manual.error && (int)b.manual.error_code == IO_ERR_BUSY && rewind->mode == IO_MODE_MOVE, "manual refused");

    io_sim_destroy(sim);
    return fails ? 1 : 0;
}
