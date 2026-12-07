#ifndef AMSCORE_H
#define AMSCORE_H

#include <stdint.h>
#include "amsIo.h"

/***********************************************************************
    The AMS node (AMS_PROTOCOL.md) without the hardware: the host's
    lines in, the replies out, the step pulses through AmsIo.

    * line(): one received line, the reply into a buffer (main loop)
    * poll(): every millisecond or so: speed ramps, inputs that end a
      move, the host watchdog (main loop)
    * tick(): at AMS_TICK_HZ from a timer interrupt: the step pulses

    The firmware (amsMain.cpp) and the PC test (Firmware/Tests/ams) both
    run this.
************************************************************************/

#define AMS_PROTOCOL_VERSION    1
#define AMS_MAX_MOTORS          8
#define AMS_MAX_INPUTS          16
#define AMS_MAX_OUTPUTS         8
#define AMS_LINE_MAX            120
#define AMS_REPLY_MAX           200
#define AMS_HOST_TIMEOUT_MS     1000

enum AmsState : uint8_t { AMS_BOOT, AMS_CONFIG, AMS_RUN, AMS_SAFE };

struct AmsMotor
{
    uint8_t step = AMS_PIN_NONE, dir = AMS_PIN_NONE, enable = AMS_PIN_NONE;
    uint8_t flags = 0;              // bit 0 invert dir, bit 1 enable active high
    bool used = false;
    bool enabled = false;

    // the move (main loop sets it up, the tick runs it)
    volatile bool active = false;
    volatile bool stepHigh = false;
    volatile int32_t position = 0;
    volatile uint32_t remaining = 0;    // steps still to make
    volatile uint32_t increment = 0;    // phase per tick: speed * 2^32 / tick rate
    uint32_t phase = 0;
    int8_t direction = 1;

    float speed = 0;                // steps/s now
    float maxSpeed = 0;
    float accel = 0;
    int8_t stopInput = -1;          // the input that ends the move, -1 none
    bool stopLevel = true;
    bool stoppedByInput = false;
};

struct AmsInput
{
    uint8_t pin = AMS_PIN_NONE;
    uint8_t flags = 0;              // bit 0 invert, bits 1-2 pull
    bool used = false;
};

struct AmsOutput
{
    uint8_t pin = AMS_PIN_NONE;
    uint8_t flags = 0;              // bit 0 invert, bit 1 safe high
    bool used = false;
    bool value = false;
};

class AmsCore
{
public:
    AmsCore(AmsIo& io, uint32_t tickHz, const char* board);

    // one received line (no '\n'); the reply ends in '\n', "" when there is none
    void line(const char* text, uint32_t nowMs, char* reply, int replySize);
    // main loop; returns true and an event line ("! safe") when there is one
    bool poll(uint32_t nowMs, char* event, int eventSize);
    // timer interrupt
    void tick();

    void bootLine(char* out, int size) const;   // "! boot ams ..."

    AmsState state() const { return state_; }
    const AmsMotor& motor(int i) const { return motors_[i]; }
    bool inputValue(int i);

private:
    bool command(const char* cmd, char** args, int n, uint32_t nowMs, char* values, int size, const char** errCode, const char** errText);
    bool apply(const char** errText);
    void releaseAll();
    void safeState();
    void updateEnables();
    void stopMotor(AmsMotor& m);
    bool pinTaken(uint8_t pin, int motorIndex) const;

    AmsIo& io_;
    uint32_t tickHz_;
    const char* board_;
    AmsState state_ = AMS_BOOT;
    AmsMotor motors_[AMS_MAX_MOTORS];
    AmsInput inputs_[AMS_MAX_INPUTS];
    AmsOutput outputs_[AMS_MAX_OUTPUTS];
    int lastSeq_ = -1;
    char lastReply_[AMS_REPLY_MAX];
    uint32_t lastHostMs_ = 0;
    uint32_t lastPollMs_ = 0;
    bool polled_ = false;
};

// helpers, public for the test
uint8_t amsChecksum(const char* text, int len);
bool amsParsePin(const char* text, uint8_t* pin);

#endif
