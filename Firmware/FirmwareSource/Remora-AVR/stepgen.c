#include "stepgen.h"
#include "board.h"

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

static volatile int32_t addValue[STEPGEN_JOINTS];
static uint32_t accumulator[STEPGEN_JOINTS];       // interrupt only (unsigned: it wraps)
static volatile int32_t count[STEPGEN_JOINTS];
static volatile uint32_t millis;
static uint8_t tick;                               // base ticks in this ms
static volatile uint8_t busyMax;                   // timer counts the interrupt took (debug)


void stepgenInit(void)
{
    // Timer2 CTC, 16 MHz / 8 = 2 MHz, 100 counts: 20 kHz
    TCCR2A = _BV(WGM21);
    TCCR2B = _BV(CS21);
    OCR2A = (uint8_t)(F_CPU / 8UL / STEPGEN_BASE_FREQ - 1);
    TIMSK2 = _BV(OCIE2A);
}


// one joint: bit STEPGEN_BIT changed -> step. Byte 2 of the accumulator holds bits 16 ... 23
#define JOINT(i, stepPort, stepBit)                                             \
    do {                                                                        \
        int32_t add = addValue[i];                                              \
        if (add)                                                                \
        {                                                                       \
            uint32_t before = accumulator[i];                                   \
            uint32_t after = before + (uint32_t)add;                            \
            accumulator[i] = after;                                             \
            if ((uint8_t)((before ^ after) >> 16) & (1u << (STEPGEN_BIT - 16))) \
            {                                                                   \
                stepPort |= _BV(stepBit);                                       \
                count[i] += add > 0 ? 1 : -1;                                   \
            }                                                                   \
        }                                                                       \
    } while (0)

ISR(TIMER2_COMPA_vect)
{
    // the pulses of the last tick end (50 us high)
    X_STEP_PORT &= (uint8_t)~_BV(X_STEP_BIT);
    Y_STEP_PORT &= (uint8_t)~_BV(Y_STEP_BIT);
    Z_STEP_PORT &= (uint8_t)~(_BV(Z_STEP_BIT) | _BV(E_STEP_BIT));      // Z and E both on port B

    JOINT(0, X_STEP_PORT, X_STEP_BIT);
    JOINT(1, Y_STEP_PORT, Y_STEP_BIT);
    JOINT(2, Z_STEP_PORT, Z_STEP_BIT);
    JOINT(3, E_STEP_PORT, E_STEP_BIT);

    if (++tick >= STEPGEN_BASE_FREQ / 1000)
    {
        tick = 0;
        millis++;
    }

    uint8_t t = TCNT2;                      // counts since the compare match: the time in here
    if (t > busyMax) busyMax = t;
}


static void setDir(uint8_t joint, uint8_t forward)
{
    switch (joint)
    {
        case 0: if (forward) X_DIR_PORT |= _BV(X_DIR_BIT); else X_DIR_PORT &= (uint8_t)~_BV(X_DIR_BIT); break;
        case 1: if (forward) Y_DIR_PORT |= _BV(Y_DIR_BIT); else Y_DIR_PORT &= (uint8_t)~_BV(Y_DIR_BIT); break;
        case 2: if (forward) Z_DIR_PORT |= _BV(Z_DIR_BIT); else Z_DIR_PORT &= (uint8_t)~_BV(Z_DIR_BIT); break;
        case 3: if (forward) E_DIR_PORT |= _BV(E_DIR_BIT); else E_DIR_PORT &= (uint8_t)~_BV(E_DIR_BIT); break;
    }
}


void stepgenSet(uint8_t joint, int32_t freq)
{
    if (joint >= STEPGEN_JOINTS) return;
    int32_t add = stepgenAdd(freq);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        // the direction with the add value, between two ticks: a step comes a base period later at
        // the earliest, the drivers' direction setup time is met (A4988 200 ns, TMC2208 20 ns)
        if (add) setDir(joint, add > 0);
        addValue[joint] = add;
    }
}


void stepgenStop(void)
{
    for (uint8_t i = 0; i < STEPGEN_JOINTS; i++) stepgenSet(i, 0);
}


void stepgenCounts(int32_t counts[STEPGEN_JOINTS])
{
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        for (uint8_t i = 0; i < STEPGEN_JOINTS; i++) counts[i] = count[i];
    }
}


uint32_t stepgenMillis(void)
{
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = millis; }
    return m;
}


uint8_t stepgenLoad(void)
{
    uint8_t b;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { b = busyMax; busyMax = 0; }
    return b;                               // of 100 counts per period: % of the CPU, the longest one
}
