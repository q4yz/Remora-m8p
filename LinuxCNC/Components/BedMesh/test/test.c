/* bedmesh.comp: load a mesh through the strobe protocol, then a nozzle at
 * 300 mm/s across a tilted bed: the Z offset must follow within a servo
 * period (the userspace compensation was 50-100 ms = 15-30 mm behind). */
#include <math.h>
#include <stdio.h>

static double x, y, offset, target, load_value, x_min, x_max, y_min, y_max, max_rate = 5.0;
static int enable, homed = 1, valid, load_index, load_strobe, load_ack, nx, ny, commit, commit_ack;
static double stage[400], grid[400];
static int gnx, gny;
static double gx0, gx1, gy0, gy1;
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

/* the mesh: 5 x 4 points over 0..200 x 0..150, a bed tilted 0.3 mm / 100 mm in X plus a bump */
static double bed(double px, double py) { return 0.003 * px + 0.001 * py; }

static void load_mesh(void) {
    int cols = 5, rows = 4;
    for (int j = 0; j < rows; j++)
        for (int i = 0; i < cols; i++) {
            load_index = j * cols + i;
            load_value = bed(200.0 * i / (cols - 1), 150.0 * j / (rows - 1));
            load_strobe = !load_strobe;
            step();                              /* one servo period per point */
            if (load_ack != load_strobe) { check(0, "load-ack follows load-strobe"); return; }
        }
    nx = cols; ny = rows; x_min = 0; x_max = 200; y_min = 0; y_max = 150;
    commit = !commit;
    step();
}

int main(void) {
    x = 100; y = 75;
    load_mesh();
    check(valid && commit_ack == commit, "a 5 x 4 mesh is taken over on commit");
    check(fabs(offset) < 1e-12, "off: no offset");

    /* switch on: the offset ramps, never jumps */
    enable = 1;
    double prev = offset, biggest = 0;
    for (int i = 0; i < 500; i++) { step(); if (fabs(offset - prev) > biggest) biggest = fabs(offset - prev); prev = offset; }
    check(biggest <= max_rate * fperiod + 1e-12, "switching on ramps at max-rate");
    check(fabs(offset - bed(100, 75)) < 1e-9, "then the offset is the mesh height under the nozzle");

    /* a top layer: back and forth across X at 300 mm/s, Y stepping */
    double worst = 0;
    int dir = 1;
    x = 20; y = 30;
    for (int i = 0; i < 1000; i++) step();       /* travel there first */
    for (int i = 0; i < 20000; i++) {
        x += dir * 0.3;                          /* 300 mm/s */
        if (x > 180 || x < 20) { dir = -dir; y += 0.4; }
        step();
        double err = fabs(offset - bed(x, y));
        if (err > worst) worst = err;
    }
    printf("  300 mm/s back and forth over a 0.3 mm / 100 mm bed: worst Z error %.5f mm\n", worst);
    check(worst < 0.002, "the offset follows the nozzle (the old compensation: up to ~0.09 mm)");

    /* Z unhomed (homing): back to 0, then the mesh again */
    homed = 0;
    for (int i = 0; i < 2000; i++) step();
    check(fabs(offset) < 1e-12, "while Z is not homed the offset is 0 (homing sees no offset)");
    homed = 1;
    for (int i = 0; i < 2000; i++) step();
    check(fabs(offset - bed(x, y)) < 1e-9, "homed again: the mesh again");

    /* outside the grid: the edge value */
    x = 250; y = -20;
    for (int i = 0; i < 2000; i++) step();
    check(fabs(offset - bed(200, 0)) < 1e-9, "outside the grid it holds the edge value");

    /* a bad grid is refused, the offset ramps back to 0 */
    nx = 1; commit = !commit; step();
    check(!valid, "a grid with one column is refused");
    for (int i = 0; i < 2000; i++) step();
    check(fabs(offset) < 1e-12, "without a valid mesh the offset returns to 0");
    return failures ? 1 : 0;
}
