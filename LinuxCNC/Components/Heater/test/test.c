/* heater.comp against a simulated heater block: heating up, holding, a
 * thermistor falling out, a cartridge that does not heat, min / max, the
 * E-stop gate and the fault chain. 1 kHz servo thread. */
#define _DEFAULT_SOURCE
#include <math.h>
#define READING(x) ((x) == (x) && fabs(x) < 1e6)
#include <stdio.h>

#define RTAPI_MSG_ERR 1
static int messages;
static void rtapi_print_msg(int level, const char *fmt, ...) { (void)level; (void)fmt; messages++; }

/* pins / params / variables, as halcompile names them */
static double pv = 22, sp, cv_in;
static int link_ok = 1, enable = 1, fault_in;
static double cv_out, error;
static int heat_ok, temp_ok, fault, fault_out, fault_code;
static double min_temp = 5, max_temp = 280, max_cv = 100, max_error = 120, hysteresis = 5;
static double heating_gain = 2, check_gain_time = 20, settle_time = 2;
static double settled, last_target, goal_temp, goal_time;
static int approaching, stalled, runaway, reported;
static const double fperiod = 0.001;

static void step(void) {
#include "body.inc"

static int failures;
static void check(int ok, const char *what) {
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

static void reset_all(void) {
    pv = 22; sp = 0; cv_in = 0; link_ok = 1; enable = 1; fault_in = 0;
    settled = last_target = goal_temp = goal_time = 0; approaching = stalled = runaway = reported = 0; error = 0;
}

/* a heater block: heats with the duty (power °C/s at 100 %), loses heat
 * to the room; `coupling` 0 = the thermistor fell out (reads the room) */
static double block = 22;
static void run(double seconds, double power, double coupling, double cooling) {
    for (int i = 0; i < (int)(seconds / fperiod); i++) {
        /* a simple P loop as the PID */
        cv_in = sp > 0 ? fmax(0, fmin(100, (sp - pv) * 10)) : 0;
        step();
        block += (cv_out / 100.0 * power - (block - 22) * cooling) * fperiod;
        pv = coupling * block + (1 - coupling) * 22;
    }
}

int main(void) {
    /* 1. heating up and holding: no fault */
    reset_all(); block = 22;
    sp = 210;
    run(120, 5.0, 1.0, 0.01);
    check(!fault && fabs(pv - 210) < 6, "heats up to 210 and holds, no fault");
    check(heat_ok && cv_out > 0, "heat-ok, output on");

    /* 2. the thermistor falls out of the block: it reads the room, the
     *    output goes to 100 %, the sum reaches max_error -> runaway */
    run(10, 5.0, 0.0, 0.01);
    check(fault && fault_code == 4 && cv_out == 0, "thermistor out: thermal runaway (4), output 0");
    check(fault_out, "fault-out set (to the E-stop latch)");
    int latched = fault;
    run(2, 5.0, 1.0, 0.01);
    check(latched && fault, "runaway stays latched while the machine is on");
    enable = 0; step();
    check(!fault && !heat_ok, "the E-stop (enable FALSE) clears it, no heating");
    enable = 1;

    /* 3. a cartridge that does not heat at all: after check_gain_time the
     *    sum decides -> "not heating" (5) */
    reset_all(); block = 22;
    sp = 200;
    run(19, 0.0, 1.0, 0.01);
    check(!fault, "no fault while the gain check runs");
    run(10, 0.0, 1.0, 0.01);
    check(fault && fault_code == 5, "not heating at the expected rate (5)");

    /* 4. a slow but steady bed: heats 2 °C within check_gain_time, never a fault */
    reset_all(); block = 22; check_gain_time = 60;
    sp = 100;
    run(600, 0.25, 1.0, 0.0005);
    check(!fault && pv > 95, "a slow bed that keeps rising reaches its target without a fault");
    check_gain_time = 20;

    /* 5. min / max temperature, also with the heater off */
    reset_all(); pv = 0.0; link_ok = 1;
    for (int i = 0; i < 1000; i++) step();
    check(!fault, "no range fault in the first settle-time after the link came up");
    for (int i = 0; i < 1500; i++) step();
    check(fault && fault_code == 1, "below min_temp: fault 1 (open thermistor)");
    pv = 22; step();
    check(!fault, "back in range: the fault goes (the E-stop latch holds the machine)");
    pv = 300; step();
    check(fault && fault_code == 2 && !temp_ok, "above max_temp: fault 2");
    pv = NAN; step();
    check(fault && fault_code == 3, "no reading: fault 3");
    pv = 0; link_ok = 0; step();
    check(!fault && !heat_ok, "link down: no range check, no heating");

    /* 6. the E-stop gate and the clamp */
    reset_all(); sp = 210; pv = 100; cv_in = 150;
    for (int i = 0; i < 3000; i++) { cv_in = 150; step(); }
    check(cv_out == 100, "cv-out clamped to max-cv");
    enable = 0; cv_in = 150; step();
    check(cv_out == 0 && !heat_ok, "E-stop: output 0");

    /* 7. the chain */
    reset_all(); fault_in = 1; step();
    check(fault_out && !fault && heat_ok, "fault-in passes on, this heater still ok");

    /* 8. a lower target while hot: no fault (cooling down is not a runaway) */
    reset_all(); block = 210; pv = 210;
    sp = 210; run(5, 5.0, 1.0, 0.01);
    sp = 180; run(60, 5.0, 1.0, 0.01);
    check(!fault, "a lower target: cooling down is no fault");

    printf("%d failure(s), %d message(s)\n", failures, messages);
    return failures != 0;
}
