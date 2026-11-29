/* jointshape.comp with the machine off / in E-stop: LinuxCNC's motion is
 * disabled and copies the joint's feedback (pos-fb-out) into its command
 * (pos-cmd-in) every servo period. Through the shaper's delays that was a
 * loop on the edge of stability (EI at 74.4 Hz rang at ~47 Hz for ever; the
 * DRO jumped, soft-limit errors followed). With enable = 0 the shaper is
 * bypassed: a disturbance is gone the next period. */
#include <math.h>
#include <stdio.h>

/* pins / params / variables, as halcompile names them */
static double pos_cmd_in, pos_fb_in, skew_ref, skew_factor, shaper_freq, test_amp, test_freq;
static double pos_cmd_out, pos_fb_out, align_delay, own_delay, active_align = -1.0;
static int shaper_active, enable = 1, shaper_type = 4;
static double damping = 0.1;
static double hist[512];
static int head, filled, n_imp;
static double imp_a[4], imp_t[4];
static double active_freq = -1.0, active_damping = -1.0, phase, amp_now;
static int active_type = -1;
static const double fperiod = 0.001;
struct __comp_state { int unused; };
static struct __comp_state *__comp_inst = 0;
#define FUNCTION(name) static void step(void)

#include "body.inc"

static int failures;
static void check(int ok, const char *what) {
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

static void reset(int en) {
    head = filled = n_imp = 0; active_freq = -1; active_type = -1; active_damping = -1; active_align = -1;
    align_delay = 0;
    phase = amp_now = 0; enable = en; shaper_freq = 74.4; shaper_type = 4; skew_factor = 0;
}

/* machine off: the board stands at P, one 12.5 um glitch in its feedback;
 * the largest deviation of LinuxCNC's command in the last second */
static double disabled_loop(int en) {
    const double P = 3.0;
    double cmd = P, worst = 0;
    reset(en);
    for (int i = 0; i < 6000; i++) {
        pos_cmd_in = cmd;
        pos_fb_in = P + (i == 100 ? 0.0125 : 0.0);
        step();
        cmd = pos_fb_out;                    /* motion disabled: pos_cmd = pos_fb */
        if (i >= 5000 && fabs(cmd - P) > worst) worst = fabs(cmd - P);
    }
    return worst;
}

/* a fast move the board cannot follow (it tops out at 150 mm/s), then
 * motion drops (following error fault / E-stop) with the board 2 mm behind:
 * the largest jump of LinuxCNC's command per period during the last second */
static double fast_move_then_off(int fix) {
    double board = 0, cmd = 0, worst = 0, prev = 0;
    reset(1);
    for (int i = 0; i < 6000; i++) {
        int on = i < 200;
        if (on) cmd = 0.4 * i;               /* 400 mm/s commanded */
        enable = fix ? on : 1;
        pos_cmd_in = cmd;
        pos_fb_in = board;
        step();
        if (on) {                            /* the board follows at most 150 mm/s */
            double d = pos_cmd_out - board, lim = 0.15;
            board += d > lim ? lim : d < -lim ? -lim : d;
        }
        prev = cmd;
        if (!on) cmd = pos_fb_out;           /* motion disabled: pos_cmd = pos_fb */
        if (i >= 5000 && fabs(cmd - prev) > worst) worst = fabs(cmd - prev);
    }
    return worst;
}

/* a joint at constant speed (300 mm/s) after standing: how far its output
 * lags the planner's command (mm), with this instance's settings */
static double lag_at_speed(double freq, int type, double align) {
    reset(1);
    shaper_freq = freq; shaper_type = type; align_delay = align;
    double cmd = 0;
    for (int i = 0; i < 50; i++) { pos_cmd_in = cmd; pos_fb_in = cmd; step(); }   /* still: settings taken over */
    for (int i = 0; i < 300; i++) {
        cmd += 0.3;
        pos_cmd_in = cmd;
        pos_fb_in = pos_cmd_out;
        step();
    }
    return pos_cmd_in - pos_cmd_out;
}

int main(void) {
    /* time alignment: X shaped (EI 74.4 Hz), Z / the extruder unshaped */
    double x_alone = lag_at_speed(74.4, 4, 0.0);
    double x_delay = own_delay;
    double z_alone = lag_at_speed(0.0, 0, 0.0);
    double y_alone = lag_at_speed(91.4, 4, 0.0);
    double y_delay = own_delay;
    double align = x_delay > y_delay ? x_delay : y_delay;
    double x = lag_at_speed(74.4, 4, align), y = lag_at_speed(91.4, 4, align), z = lag_at_speed(0.0, 0, align);
    printf("  300 mm/s: lag behind the planner without alignment X %.2f Y %.2f Z %.2f mm; aligned (%.2f ms) X %.3f Y %.3f Z %.3f mm\n",
           x_alone, y_alone, z_alone, align * 1000, x, y, z);
    check(x_alone > 1.5 && z_alone < 0.01, "the bug: X lags 1.7 mm behind Z / the extruder at 300 mm/s");
    check(fabs(x - z) < 0.01 && fabs(y - z) < 0.01, "aligned: X, Y and Z lag the same (all joints in step)");


    double fm_old = fast_move_then_off(0), fm_new = fast_move_then_off(1);
    printf("  fast move the board cannot follow, then E-stop: DRO jump per period 4-5 s later: shaper on %.3f mm, bypassed %.2e mm\n", fm_old, fm_new);
    check(fm_old > 0.01, "the bug: after E-stop the DRO keeps jumping");
    check(fm_new < 1e-9, "bypassed: it stands still at the board's position");

    double old = disabled_loop(1), now = disabled_loop(0);
    printf("  machine off, EI 74.4 Hz: deviation 4-5 s after a glitch: shaper on %.2e mm, bypassed %.2e mm\n", old, now);
    check(old > 1e-4, "the shaper in that loop keeps ringing (the bug)");
    check(now < 1e-9, "bypassed while the machine is off, it settles at once");

    /* the machine comes on at a new place: no jump, then shaping works */
    reset(0);
    for (int i = 0; i < 50; i++) { pos_cmd_in = 7.0; pos_fb_in = 7.0; step(); }
    enable = 1;
    pos_cmd_in = 7.0; pos_fb_in = 7.0; step();
    check(fabs(pos_cmd_out - 7.0) < 1e-12, "switching on: the step generator gets the position, no jump");
    double lag = 0;
    for (int i = 0; i < 100; i++) {
        pos_cmd_in = 7.0 + 0.1 * i;          /* a 100 mm/s move */
        pos_fb_in = pos_cmd_out;
        step();
        if (pos_cmd_in - pos_cmd_out > lag) lag = pos_cmd_in - pos_cmd_out;
    }
    check(shaper_active && lag > 0.1, "on, the shaper shapes the move again");
    check(fabs(pos_cmd_in - pos_fb_out) < 0.11, "and LinuxCNC's following error is the step generator's own");
    return failures ? 1 : 0;
}
