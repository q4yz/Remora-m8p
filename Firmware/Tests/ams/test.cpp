// PC test of AmsCore: the protocol, the configuration and the moves on simulated pins
#include "AmsCore.h"
#include <stdio.h>
#include <string.h>
#include <string>

static int fails;
#define CHECK(c) do { if (c) printf("  ok   %s\n", #c); else { printf("  FAIL %s (line %d)\n", #c, __LINE__); fails++; } } while (0)

struct SimIo : AmsIo {
    bool level[256] = {}, output[256] = {}, configured[256] = {};
    uint8_t pull[256] = {};
    int steps[256] = {};            // rising edges per pin
    bool pinExists(uint8_t pin) override { return pin != AMS_PIN_NONE && (pin >> 4) <= 4; }   // PA ... PE
    bool pinReserved(uint8_t pin) override { return pin == 0x09 || pin == 0x0A; }            // the link PA_9 / PA_10
    void configureInput(uint8_t pin, uint8_t p) override { configured[pin] = true; output[pin] = false; pull[pin] = p; }
    void configureOutput(uint8_t pin, bool l) override { configured[pin] = true; output[pin] = true; write(pin, l); }
    void release(uint8_t pin) override { configured[pin] = false; output[pin] = false; }
    void write(uint8_t pin, bool l) override { if (l && !level[pin]) steps[pin]++; level[pin] = l; }
    bool read(uint8_t pin) override { return level[pin]; }
    float analog[256] = {};
    bool analogCapable(uint8_t pin) override { return (pin >> 4) == 0 && (pin & 15) <= 7; }   // PA_0 ... PA_7
    void configureAnalog(uint8_t pin) override { configured[pin] = true; output[pin] = false; }
    float readAnalog(uint8_t pin) override { return analog[pin]; }
};

static const uint32_t TICK = 20000;
static SimIo* io;
static AmsCore* core;
static uint32_t nowMs;
static int seq;

static std::string send(const char* cmd, bool checksum = true);
static std::string say(const char* cmd) { std::string r = send(cmd); printf("  (%s -> %s)\n", cmd, r.c_str()); return r; }
static std::string send(const char* cmd, bool checksum)
{
    char line[160], body[140], reply[256];
    int len = snprintf(body, sizeof(body), "%d %s", seq++ & 255, cmd);
    if (checksum) snprintf(line, sizeof(line), "%s *%02X", body, amsChecksum(body, len));
    else snprintf(line, sizeof(line), "%s", body);
    core->line(line, nowMs, reply, sizeof(reply));
    std::string r(reply);
    // check and strip the reply's checksum
    size_t star = r.rfind(" *");
    if (star != std::string::npos) {
        unsigned sum = strtoul(r.c_str() + star + 2, nullptr, 16);
        if (sum != amsChecksum(r.c_str(), (int)star)) return "BAD CHECKSUM";
        r = r.substr(0, star);
    }
    size_t sp = r.find(' ');
    return sp == std::string::npos ? r : r.substr(sp + 1);     // without the seq
}

// run ms milliseconds: the tick at TICK Hz, poll every ms; the host polls STATUS every 200 ms
static std::string events;
static void run(int ms, bool host = true, void (*each)(int) = nullptr)
{
    for (int t = 0; t < ms; t++) {
        for (uint32_t k = 0; k < TICK / 1000; k++) core->tick();
        nowMs++;
        char ev[64];
        if (core->poll(nowMs, ev, sizeof(ev))) events += ev;
        if (host && nowMs % 200 == 0) send("STATUS");
        if (each) each(t);
    }
}

static void fresh()
{
    delete core; delete io;
    io = new SimIo();
    core = new AmsCore(*io, TICK, "Test");
    nowMs = 1000; seq = 0; events.clear();
}

static bool startsWith(const std::string& s, const char* p) { return s.compare(0, strlen(p), p) == 0; }

static void configure()
{
    send("CLEAR");
    send("MOTOR 0 PC_2 PB_9 PC_3 0");
    send("MOTOR 1 PB_8 PB_7 PC_3 1");       // same enable pin, dir inverted
    send("INPUT 0 PA_5 2");                 // pull up
    send("INPUT 1 PA_6 3");                 // inverted, pull up
    send("OUTPUT 0 PB_0 2");                // safe high
}

static void testHelpers()
{
    printf("helpers\n");
    uint8_t p;
    CHECK(amsParsePin("PB_4", &p) && p == 0x14);
    CHECK(amsParsePin("PC_13", &p) && p == 0x2D);
    CHECK(amsParsePin("-", &p) && p == AMS_PIN_NONE);
    CHECK(!amsParsePin("PB_16", &p));
    CHECK(!amsParsePin("PZ_1", &p));
    CHECK(!amsParsePin("B4", &p));
    CHECK(amsChecksum("ab", 2) == ('a' ^ 'b'));
    char boot[80];
    fresh();
    core->bootLine(boot, sizeof(boot));
    CHECK(startsWith(boot, "! boot ams 2 Test *"));
}

static void testProtocol()
{
    printf("protocol\n");
    fresh();
    CHECK(send("HELLO", false) == "ok ams 2 Test boot");
    CHECK(send("STATUS", false) == "ok boot 0 0");
    CHECK(startsWith(send("CLEAR", false), "err checksum"));
    CHECK(startsWith(say("FOO"), "err unknown"));
    CHECK(startsWith(send("MOVE 0 10 100 0"), "err state"));
    CHECK(startsWith(send("COMMIT"), "err state"));

    // a corrupt line gets no reply
    char reply[64];
    core->line("5 CLEAR *00", nowMs, reply, sizeof(reply));
    CHECK(reply[0] == '\0');

    // a retry (same seq) gets the same reply, the command does not run again
    configure();
    CHECK(send("COMMIT") == "ok 2 2 1");
    seq = 50;
    CHECK(send("MOVE 0 1000 1000 0") == "ok");
    seq = 50;
    CHECK(send("MOVE 0 1000 1000 0") == "ok");      // not busy: it was not run again
    run(1100);
    CHECK(core->motor(0).position == 1000);
}

static void testConfig()
{
    printf("config\n");
    fresh();
    configure();
    CHECK(core->state() == AMS_CONFIG);
    CHECK(send("COMMIT") == "ok 2 2 1");
    CHECK(core->state() == AMS_RUN);
    CHECK(io->output[0x22] && io->output[0x19] && io->output[0x23]);    // step, dir, enable
    CHECK(io->level[0x23]);                         // enable active low: off = high
    CHECK(!io->output[0x05] && io->pull[0x05] == 1);
    CHECK(io->output[0x10] && io->level[0x10]);     // output safe high
    CHECK(startsWith(send("MOTOR 2 PA_1 PA_2 - 0"), "err state"));

    // pin checks
    const char* bad[][2] = {
        { "MOTOR 0 PA_9 PB_9 - 0", "link pin" },
        { "MOTOR 0 PF_1 PB_9 - 0", "no such port" },
        { "MOTOR 0 PB_9 PB_9 - 0", "step = dir" },
        { "INPUT 0 PC_2 0", "input on a step pin" },
        { "INPUT 0 PC_3 0", "input on the enable pin" },
        { "OUTPUT 0 PB_9 0", "output on a dir pin" },
    };
    for (auto& b : bad) {
        send("CLEAR");
        send(b[0]);
        if (strstr(b[0], "MOTOR") == nullptr) send("MOTOR 0 PC_2 PB_9 PC_3 0");
        std::string r = send("COMMIT");
        printf("  (%s: %s)\n", b[1], r.c_str());
        CHECK(startsWith(r, "err config"));
        CHECK(core->state() == AMS_BOOT);
    }
    send("CLEAR");
    CHECK(startsWith(send("MOTOR 0 - PB_9 - 0"), "err pin"));
    CHECK(startsWith(send("MOTOR 9 PA_1 PB_9 - 0"), "err syntax"));
    CHECK(startsWith(send("INPUT 16 PA_1 0"), "err"));
    // a configuration after CLEAR releases the old pins
    configure();
    send("COMMIT");
    send("CLEAR");
    CHECK(!io->configured[0x22] && !io->configured[0x05]);
}

static void testMove()
{
    printf("move\n");
    fresh();
    configure();
    send("COMMIT");

    // full speed, no ramp: 1000 steps at 2000/s = 500 ms
    CHECK(send("MOVE 0 1000 2000 0") == "ok");
    CHECK(!io->level[0x23]);                    // enabled (active low)
    CHECK(io->level[0x19]);                     // dir forward
    CHECK(startsWith(send("MOVE 0 10 100 0"), "err busy"));
    run(450);
    CHECK(core->motor(0).active);
    run(100);
    CHECK(!core->motor(0).active);
    CHECK(core->motor(0).position == 1000);
    CHECK(io->steps[0x22] == 1000);
    CHECK(say("STATUS") == "ok run 2 1 1000:2 0:0");   // input 1 inverted: reads 1

    // backwards, motor 1 has dir inverted
    CHECK(send("MOVE 1 -300 3000 0") == "ok");
    CHECK(io->level[0x17]);
    run(200);
    CHECK(core->motor(1).position == -300);

    // ramp: 5000 steps, 10000/s, 20000/s²: up 0.5 s, down 0.5 s, about 1 s in all
    io->steps[0x22] = 0;
    CHECK(send("MOVE 0 -5000 10000 20000") == "ok");
    CHECK(!io->level[0x19]);
    run(1500);
    CHECK(core->motor(0).position == -4000);
    CHECK(io->steps[0x22] == 5000);

    // the ramp takes longer than full speed would: no step is skipped, the end is slow
    fresh();
    configure();
    send("COMMIT");
    send("MOVE 0 5000 10000 20000");
    run(400);
    int afterUp = core->motor(0).position;
    CHECK(afterUp > 400 && afterUp < 2000);     // still accelerating (full speed would be 4000)
    run(1200);
    CHECK(core->motor(0).position == 5000);

    // speed above tick / 2
    CHECK(startsWith(send("MOVE 0 10 20000 0"), "err syntax"));
    CHECK(startsWith(send("MOVE 5 10 100 0"), "err index"));
    CHECK(send("MOVE 0 0 100 0") == "ok");
}

static void testStopOnInput()
{
    printf("stop on input\n");
    fresh();
    configure();
    send("COMMIT");

    // feed until input 0 reads 1: the sensor sees the filament after 300 ms
    CHECK(send("MOVE 0 100000 2000 0 0 1") == "ok");
    run(300);
    io->level[0x05] = true;
    run(5);
    CHECK(!core->motor(0).active);
    int pos = core->motor(0).position;
    printf("  (pos %d)\n", pos);
    CHECK(pos > 550 && pos < 620);
    CHECK(send("STATUS").find(":6") != std::string::npos);     // enabled, ended on its input

    // already at the level: no move, flagged
    CHECK(send("MOVE 0 1000 2000 0 0 1") == "ok");
    CHECK(!core->motor(0).active && core->motor(0).stoppedByInput);
    // inverted input 1: low pin = 1
    io->level[0x06] = true;
    CHECK(send("MOVE 1 1000 2000 0 1 1") == "ok");
    run(100);
    io->level[0x06] = false;
    run(2);
    CHECK(!core->motor(1).active && core->motor(1).stoppedByInput);
    CHECK(startsWith(send("MOVE 0 10 100 0 7 1"), "err index"));
}

static void testStopHaltEnable()
{
    printf("stop, halt, enable\n");
    fresh();
    configure();
    send("COMMIT");

    // STOP decelerates: fewer steps than asked, more than at once
    send("MOVE 0 100000 8000 16000");
    run(1000);
    int at = core->motor(0).position;
    CHECK(send("STOP 0") == "ok");
    run(1000);
    int stopped = core->motor(0).position;
    CHECK(!core->motor(0).active);
    CHECK(stopped - at > 1000 && stopped - at < 3000);     // v²/2a = 8000²/32000 = 2000

    // shared enable: on while any motor is enabled
    CHECK(send("ENABLE 1 1") == "ok");
    CHECK(send("ENABLE 0 0") == "ok");
    CHECK(!io->level[0x23]);                    // motor 1 still enabled
    CHECK(send("ENABLE 1 0") == "ok");
    CHECK(io->level[0x23]);

    // HALT: everything stops and is disabled at once
    send("MOVE 0 100000 8000 0");
    send("MOVE 1 100000 8000 0");
    run(100);
    CHECK(send("HALT") == "ok");
    int p0 = core->motor(0).position, p1 = core->motor(1).position;
    run(100);
    CHECK(core->motor(0).position == p0 && core->motor(1).position == p1);
    CHECK(io->level[0x23]);
    CHECK(!io->level[0x22] && !io->level[0x18]);    // no step pin left high

    // outputs
    CHECK(send("SET 0 0") == "ok");
    CHECK(!io->level[0x10]);
    CHECK(say("STATUS") == "ok run 2 0 " + std::to_string(p0) + ":0 " + std::to_string(p1) + ":0");
    CHECK(startsWith(send("SET 3 1"), "err index"));
}

static void testWatchdog()
{
    printf("watchdog\n");
    fresh();
    configure();
    send("COMMIT");
    send("SET 0 0");
    send("MOVE 0 100000 2000 0");
    run(500, false);
    CHECK(core->state() == AMS_RUN);
    run(600, false);                            // host silent for 1100 ms
    CHECK(core->state() == AMS_SAFE);
    CHECK(startsWith(events, "! safe *"));
    CHECK(!core->motor(0).active && !core->motor(0).enabled);
    CHECK(io->level[0x23]);                     // disabled
    CHECK(io->level[0x10]);                     // output back at its safe level
    events.clear();
    run(2000, false);
    CHECK(events.empty());                      // said once
    // the host is back: run, motors stay disabled
    CHECK(startsWith(send("STATUS"), "ok run"));
    CHECK(core->state() == AMS_RUN);
    CHECK(io->level[0x23]);
    // not configured: no watchdog
    fresh();
    run(3000, false);
    CHECK(core->state() == AMS_BOOT && events.empty());
}

static void testGate()
{
    printf("gate (the host's E-stop chain on an input)\n");
    fresh();
    send("CLEAR");
    send("MOTOR 0 PC_2 PB_9 PC_3 0");
    CHECK(send("GATE PA_8 2") == "ok");            // pull up, not inverted
    io->level[0x08] = false;                        // off at COMMIT: gated from the start
    CHECK(send("COMMIT") == "ok 1 0 0");
    CHECK(startsWith(send("STATUS"), "ok gated"));
    CHECK(startsWith(send("MOVE 0 1000 1000 0"), "err gate"));
    CHECK(startsWith(send("ENABLE 0 1"), "err gate"));
    CHECK(send("ENABLE 0 0") == "ok");             // letting go is always allowed
    io->level[0x08] = true;
    run(2);
    CHECK(events.find("! ungated") != std::string::npos);
    CHECK(startsWith(send("STATUS"), "ok run"));
    CHECK(send("MOVE 0 100000 4000 0") == "ok");
    run(50);
    CHECK(core->motor(0).active);
    int before = io->steps[0x22];
    events.clear();
    io->level[0x08] = false;                        // E-stop: stops within a poll
    run(1);
    CHECK(events.find("! gated") != std::string::npos);
    CHECK(!core->motor(0).active && !core->motor(0).enabled);
    CHECK(io->level[0x23] == true);                 // enable (active low) released
    run(50);
    CHECK(io->steps[0x22] - before <= 20);          // nothing after the poll that saw it
    CHECK(startsWith(send("MOVE 0 10 100 0"), "err gate"));
    send("CLEAR");
    CHECK(!io->configured[0x08]);
}

static void testAnalog()
{
    printf("analog channels\n");
    fresh();
    send("CLEAR");
    CHECK(startsWith(send("ADC 0 PB_0"), "ok"));   // no ADC on PB_0 here: COMMIT refuses it
    CHECK(startsWith(send("COMMIT"), "err config"));
    send("CLEAR");
    CHECK(startsWith(send("ADC 4 PA_1"), "err index"));
    send("MOTOR 0 PC_2 PB_9 PC_3 0");
    CHECK(send("ADC 1 PA_1") == "ok");
    CHECK(startsWith(send("ADC 2 PA_1"), "ok"));   // the same pin twice: COMMIT refuses it
    CHECK(startsWith(send("COMMIT"), "err config"));
    send("CLEAR");
    send("MOTOR 0 PC_2 PB_9 PC_3 0");
    send("ADC 1 PA_1");
    CHECK(send("COMMIT") == "ok 1 0 0");
    io->analog[0x01] = 0.25f;
    run(5);
    std::string st = send("STATUS");
    CHECK(st.find(" a1:2500") != std::string::npos);
    io->analog[0x01] = 0.75f;
    run(1);
    CHECK(core->analogValue(1) > 0.25f && core->analogValue(1) < 0.75f);   // filtered
    run(50);
    CHECK(send("STATUS").find(" a1:7500") != std::string::npos);
}

static void testFollow()
{
    printf("follow (buffer feedback)\n");
    fresh();
    send("CLEAR");
    send("MOTOR 0 PC_2 PB_9 PC_3 0");
    send("INPUT 0 PA_5 0");
    send("ADC 0 PA_1");
    send("COMMIT");
    io->analog[0x01] = 0.5f;                        // neutral
    run(5);
    CHECK(startsWith(send("FOLLOW 0 A3 5000 2000 4000 0 0"), "err index"));
    CHECK(startsWith(send("FOLLOW 0 A0 5000 0 4000 0 0"), "err syntax"));
    CHECK(send("FOLLOW 0 A0 5000 2000 4000 0 0") == "ok");
    run(50);
    int at = io->steps[0x22];
    run(100);
    CHECK(io->steps[0x22] - at == 0);               // at neutral: no feed
    CHECK(startsWith(send("MOVE 0 10 100 0"), "err busy"));
    io->analog[0x01] = 0.6f;                        // half way to full demand: half speed
    run(100);
    at = io->steps[0x22];
    run(1000);
    int half = io->steps[0x22] - at;
    CHECK(half > 1800 && half < 2200);
    io->analog[0x01] = 0.9f;                        // full speed
    run(100);
    at = io->steps[0x22];
    run(1000);
    CHECK(io->steps[0x22] - at > 3900);
    io->analog[0x01] = 0.2f;                        // compressed: no feed, never back
    run(100);
    at = io->steps[0x22];
    run(200);
    CHECK(io->steps[0x22] - at == 0);
    std::string st = send("STATUS");
    CHECK(st.find(":10") != std::string::npos);    // following (8) + enabled (2)
    CHECK(send("FOLLOW 0 0") == "ok");
    CHECK(!core->motor(0).active);

    // full demand for the limit: jam / runout, the motor stops
    events.clear();
    io->analog[0x01] = 1.0f;
    CHECK(send("FOLLOW 0 A0 5000 2000 4000 0 2000") == "ok");
    run(1000);
    CHECK(events.find("! follow 0 limit") != std::string::npos);
    CHECK(!core->motor(0).active);
    CHECK(send("STATUS").find(":18") != std::string::npos);   // limit hit (16) + enabled (2)

    // a reversed sensor (negative band) and a digital source
    io->analog[0x01] = 0.1f;
    CHECK(send("FOLLOW 0 A0 5000 -2000 4000 0 0") == "ok");
    run(100);
    at = io->steps[0x22];
    run(500);
    CHECK(io->steps[0x22] - at > 1900);
    send("FOLLOW 0 0");
    CHECK(send("FOLLOW 0 I0 0 0 3000 0 0") == "ok");
    io->level[0x05] = false;
    run(10);
    at = io->steps[0x22];
    run(200);
    CHECK(io->steps[0x22] - at == 0);
    io->level[0x05] = true;
    run(500);
    CHECK(io->steps[0x22] - at > 1300);
    send("HALT");
    CHECK(!core->motor(0).active && !core->motor(0).following);
}

int main()
{
    testHelpers();
    testProtocol();
    testConfig();
    testMove();
    testStopOnInput();
    testStopHaltEnable();
    testWatchdog();
    testGate();
    testAnalog();
    testFollow();
    printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
