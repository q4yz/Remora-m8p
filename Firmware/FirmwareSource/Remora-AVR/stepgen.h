#ifndef STEPGEN_H
#define STEPGEN_H

#include <stdint.h>

/***********************************************************************
    Step generators: the DDS of the Remora stepgen (a step each time bit
    STEPGEN_BIT of the accumulator changes) in the Timer2 interrupt at
    STEPGEN_BASE_FREQ. A step pulse lasts one base period (50 us), so the
    maximum step rate is half the base frequency, 10 kHz.

    The frequency is turned into the add value in the main loop (no
    multiplication in the interrupt), the direction pin is set there too,
    together with the add value: at least one base period before the next
    step.
************************************************************************/

#define STEPGEN_BASE_FREQ   20000
#define STEPGEN_JOINTS      4
#define STEPGEN_BIT         22
#define STEPGEN_FREQ_MAX    (STEPGEN_BASE_FREQ / 2)

void stepgenInit(void);
void stepgenSet(uint8_t joint, int32_t freq);       // steps / s, limited to +-STEPGEN_FREQ_MAX
void stepgenStop(void);                             // all joints
void stepgenCounts(int32_t counts[STEPGEN_JOINTS]); // step positions
uint32_t stepgenMillis(void);                       // ms since the start (the base thread counts them)
uint8_t stepgenLoad(void);                          // % of the CPU in the interrupt (debug, measured)

// the add value of a frequency: 2^STEPGEN_BIT / base per step / s, in 24.8 fixed point
#define STEPGEN_ADD_Q8      ((int32_t)((1UL << (STEPGEN_BIT + 8)) / STEPGEN_BASE_FREQ))
static inline int32_t stepgenAdd(int32_t freq)
{
    if (freq > STEPGEN_FREQ_MAX) freq = STEPGEN_FREQ_MAX;
    else if (freq < -STEPGEN_FREQ_MAX) freq = -STEPGEN_FREQ_MAX;
    int32_t a = freq * STEPGEN_ADD_Q8;              // <= 10000 * 53687, no overflow
    return a >= 0 ? (a >> 8) : -((-a) >> 8);
}

#endif
