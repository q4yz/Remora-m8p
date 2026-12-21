#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* Harness matching ams_feed.comp pins and variables */
static int enable = 0;
static int reset = 0;
static int program_running = 0;
static double e_pos = 0.0;
static double buffer = 0.5;
static int has_buffer = 0;
static double buffer_neutral = 0.5;
static double buffer_tension = 0.9;
static double buffer_limit = 50.0;
static double trim_gain = 5.0;
static double adapt_rate = 0.002;
static double init_ratio = 1.0;

static double target_pos = 0.0;
static int active = 0;
static double feed_ratio = 1.0;
static double buffer_error = 0.0;
static int buffer_fault = 0;
static double tension_mm = 0.0;

static int initialized = 0;
static int prev_enable = 0;
static int prev_reset = 0;
static double hwm = 0.0;
static double target_accum = 0.0;

static double clampd(double v, double lo, double hi)
{
    if (!(v >= lo)) return lo;
    if (v > hi) return hi;
    return v;
}

static void step(void)
{
#include "body.inc"

static int fails = 0;
#define CHECK(cond, msg) do { \
    if (!(cond)) { fprintf(stderr, "FAIL: %s (line %d)\n", msg, __LINE__); fails++; } \
} while (0)

static void reset_all(void)
{
    enable = 0; reset = 0; program_running = 0; e_pos = 0.0;
    buffer = 0.5; has_buffer = 0; buffer_neutral = 0.5; buffer_tension = 0.9;
    buffer_limit = 50.0; trim_gain = 5.0; adapt_rate = 0.002; init_ratio = 1.0;
    target_pos = 0.0; active = 0; feed_ratio = 1.0; buffer_error = 0.0;
    buffer_fault = 0; tension_mm = 0.0;
    initialized = 0; prev_enable = 0; prev_reset = 0; hwm = 0.0; target_accum = 0.0;
}

int main(void)
{
    /* 1. Pure feed-forward: high-water mark ignores retract & unretract */
    reset_all();
    e_pos = 100.0;
    enable = 1;
    step();
    CHECK(active == 1, "active when enabled");
    CHECK(fabs(target_pos - 0.0) < 1e-6, "starts at 0 relative to e_pos");

    e_pos = 110.0;
    step();
    CHECK(fabs(target_pos - 10.0) < 1e-6, "tracks 10 mm forward");

    e_pos = 105.0; /* retract 5 mm */
    step();
    CHECK(fabs(target_pos - 10.0) < 1e-6, "retract does not pull target back");

    e_pos = 109.0; /* partial unretract */
    step();
    CHECK(fabs(target_pos - 10.0) < 1e-6, "unretract below HWM nets to zero");

    e_pos = 115.0; /* 5 mm past HWM */
    step();
    CHECK(fabs(target_pos - 15.0) < 1e-6, "advances only past HWM");

    /* 2. Buffer trim + ratio adaptation (both polarities) */
    reset_all();
    has_buffer = 1;
    buffer_neutral = 0.5;
    buffer_tension = 0.9;
    trim_gain = 4.0;
    adapt_rate = 0.01;
    enable = 1;
    e_pos = 0.0;
    buffer = 0.7; /* err = +0.5 */
    step();
    CHECK(fabs(buffer_error - 0.5) < 1e-6, "normalized error is +0.5");
    CHECK(fabs(target_pos - 2.0) < 1e-6, "trim adds trim_gain * err");

    e_pos = 10.0; /* 10 mm advance at err = +0.5 -> ratio += 0.01 * 0.5 * 10 = +0.05 */
    step();
    CHECK(fabs(feed_ratio - 1.05) < 1e-6, "feed_ratio adapts upward under tension");

    /* Inverted polarity: buffer_tension < buffer_neutral */
    reset_all();
    has_buffer = 1;
    buffer_neutral = 0.5;
    buffer_tension = 0.1;
    enable = 1;
    buffer = 0.1; /* full tension */
    step();
    CHECK(fabs(buffer_error - 1.0) < 1e-6, "inverted polarity full tension is +1.0");

    /* 3. Buffer limit pause only while program_running */
    reset_all();
    has_buffer = 1;
    buffer_neutral = 0.5;
    buffer_tension = 0.9;
    buffer_limit = 20.0;
    adapt_rate = 0.0;
    enable = 1;
    buffer = 0.95; /* err > 1.0 */
    program_running = 0;
    e_pos = 0.0; step();
    e_pos = 30.0; step();
    CHECK(buffer_fault == 0, "no fault when program not running");

    program_running = 1;
    e_pos = 40.0; step(); /* 10 mm at full tension */
    CHECK(buffer_fault == 0, "no fault below buffer_limit");
    e_pos = 50.0; step(); /* 20 mm at full tension */
    CHECK(buffer_fault == 1, "fault asserted at buffer_limit");

    /* Reset clears fault and HWM */
    reset = 1; step();
    CHECK(buffer_fault == 0, "reset clears buffer_fault");
    CHECK(fabs(tension_mm - 0.0) < 1e-6, "reset clears tension_mm");

    return fails ? 1 : 0;
}
