/***********************************************************************
    io-board against the firmware's own node logic (CanNode*.cpp), not the
    simulator: the handshake, the link state and moves, on a line that
    loses frames; then the program itself on a pseudo terminal, with the
    cable pulled out.
************************************************************************/
#include "CanNode.h"
#include "canNodeIoSim.h"
#include "io_board_core.h"
#include "serialFrame.h"
#include "stubs/hal.h"

#include <asm/termbits.h>
#include <atomic>
#include <deque>
#include <fcntl.h>
#include <map>
#include <math.h>
#include <memory>
#include <stdarg.h>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <vector>

uint32_t sim_uid[3] = { 0x11223344, 0x55667788, 0x99AABBCC };

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static std::vector<std::string> logged;
static void onLog(const char* t) { logged.push_back(t); }
static int loggedCount(const char* part)
{
    int n = 0;
    for (auto& l : logged) n += l.find(part) != std::string::npos;
    return n;
}

/* the node's end of the line: as SerialCanBus, over byte queues */
struct Wire : CanBus
{
    std::deque<uint8_t> toNode, toHost;
    serialFrameDecoder_t dec;
    Wire() { serialFrameDecoderInit(&dec); }
    bool start() override { return true; }
    bool send(const canFrame_t& f) override
    {
        uint8_t w[SERIAL_FRAME_MAX_WIRE];
        size_t n = serialFrameEncode(f.id, f.extended, f.len, f.data, w);
        toHost.insert(toHost.end(), w, w + n);
        return true;
    }
    bool receive(canFrame_t& f) override
    {
        while (!toNode.empty())
        {
            uint8_t b = toNode.front();
            toNode.pop_front();
            if (serialFrameDecoderFeed(&dec, b, &f.id, &f.extended, &f.len, f.data)) return true;
        }
        return false;
    }
    void service() override {}
    uint16_t getErrorCount() override { return dec.errors; }
    void printStatus() override {}
};

struct Rig
{
    Wire wire;
    SimIo io;
    std::unique_ptr<CanNode> node;
    io_board_t host;
    uint32_t now = 1000;
    uint32_t boot = 1000;
    int losePercent = 0;            /* host -> node: one byte missing in so many frames */
    int loseTargets = 0;            /* the next n frames of a kind get lost */
    int loseStops = 0;
    bool deaf = false;              /* the node hears nothing */
    bool gone = false;              /* the port is gone */
    std::vector<std::string> args;

    explicit Rig(std::vector<std::string> a) : args(a) { resetNode(); startHost(); }

    void resetNode()
    {
        simIo = &io;
        node.reset(new CanNode(&wire));
        wire.toNode.clear();
        boot = now;
    }

    void startHost()
    {
        io_board_init(&host);
        std::vector<char*> argv = { (char*)"io-board" };
        for (auto& a : args) argv.push_back((char*)a.c_str());
        CHECK(io_board_parse_args(&host, (int)argv.size(), argv.data()));
        host.log = onLog;
        host.transport.ctx = this;
        host.transport.write_bytes = [](void* c, const uint8_t* b, size_t n) -> int {
            Rig* r = (Rig*)c;
            if (r->gone) return -1;
            uint8_t type = b[1] == SLIP_ESC ? 0 : b[1];
            uint32_t id = type ? b[2] | (b[3] << 8) : 0;
            if (r->deaf) return (int)n;
            if (id == CAN_ID_POS_CMD + 1u)
            {
                if ((b[4] >> 4) == POS_CMD_TARGET && r->loseTargets > 0) { r->loseTargets--; return (int)n; }
                if ((b[4] >> 4) == POS_CMD_STOP && r->loseStops > 0) { r->loseStops--; return (int)n; }
            }
            size_t skip = rand() % 100 < r->losePercent ? 1 + rand() % (n - 2) : n;
            for (size_t i = 0; i < n; i++) if (i != skip) r->wire.toNode.push_back(b[i]);
            return (int)n;
        };
        host.transport.read_bytes = [](void* c, uint8_t* b, size_t max) -> int {
            Rig* r = (Rig*)c;
            if (r->gone) return -1;
            size_t n = 0;
            while (n < max && !r->wire.toHost.empty()) { b[n++] = r->wire.toHost.front(); r->wire.toHost.pop_front(); }
            return (int)n;
        };
    }

    void run(uint32_t ms, bool withHost = true)
    {
        while (ms--)
        {
            now++;
            for (int k = 0; k < CAN_NODE_BASE_FREQ / 1000; k++) node->baseTick();
            node->service(now - boot);
            if (withHost && now % 10 == 0) io_board_step(&host, now);
        }
    }

    int msUntil(bool connected, int limit)
    {
        int ms = 0;
        while (host.connected != connected && ms < limit) { run(1); ms++; }
        return ms;
    }

    void move(double mm, double speed)
    {
        host.cmd.motor = 0;
        host.cmd.distance = mm;
        host.cmd.speed = speed;
        host.cmd.stop_mode = IO_STOP_NONE;
        host.cmd.start = true;
        run(20);
        host.cmd.start = false;
    }
};

static const std::vector<std::string> ARGS = {
    "--name=board1", "--input=pa5=PA_5:2", "--output=pa1=PA_1:0", "--analog=pa4=PA_4",
    "--motor=slot-0=PC_2,PB_9,PC_3:0:0:100:500",
};

static void linkTests()
{
    Rig r(ARGS);
    CHECK(r.msUntil(true, 1000) < 1000);
    CHECK(r.node->getState() == NODE_STATE_RUNNING && r.node->getModuleCount() == 4);
    r.io.level[CAN_PIN(0, 5)] = true;
    r.host.outputs[0].value = true;
    r.run(100);
    CHECK(r.host.inputs[0].value && r.io.level[CAN_PIN(0, 1)]);
    CHECK(r.host.firmware == 0x1a2b3c4du && loggedCount("firmware 1a2b3c4d") == 1);

    /* LinuxCNC restarts, the board does not: right away (still RUNNING) and later (SAFE) */
    for (int i = 0; i < 10; i++)
    {
        r.run(i % 2 ? 2000 : 20, false);
        r.startHost();
        CHECK(r.msUntil(true, 1000) < 1000);
        r.run(200);
        CHECK(r.host.connected);
    }

    /* the board resets */
    for (int i = 0; i < 10; i++)
    {
        r.resetNode();
        CHECK(r.msUntil(false, 500) < 500);
        CHECK(r.msUntil(true, 1000) < 1000);
        CHECK(r.node->getState() == NODE_STATE_RUNNING);
    }

    /* 5 minutes: never down, no damaged frame */
    logged.clear();
    r.run(300000);
    CHECK(r.host.connected && logged.empty() && r.host.rx_errors == 0);

    /* a line that damages frames: it connects and stays */
    r.losePercent = 20;
    for (int i = 0; i < 20; i++)
    {
        r.startHost();
        CHECK(r.msUntil(true, 2000) < 2000);
    }
    r.run(1000);
    CHECK(r.host.rx_errors > 0);
    r.losePercent = 0;
    r.run(500);

    /* the node hears nothing, its heartbeats still come: not connected, the move fails */
    r.host.enable = true;
    r.move(100, 20);
    CHECK(r.host.cmd.active && r.node->getPosMotorMoving(0));
    r.deaf = true;
    logged.clear();
    CHECK(r.msUntil(false, 500) < 300);
    CHECK(loggedCount("safe state") == 1 && !r.host.inputs[0].value);
    r.run(500);
    CHECK(!r.host.connected && logged.size() == 1);
    CHECK(r.host.cmd.done && r.host.cmd.error && r.host.cmd.error_code == IO_ERR_LINK);
    CHECK(!r.node->getPosMotorMoving(0));
    r.deaf = false;
    CHECK(r.msUntil(true, 500) < 300);

    /* the cable is pulled */
    r.gone = true;
    CHECK(r.msUntil(false, 500) <= 10);
    r.run(300);
    r.gone = false;
    CHECK(r.msUntil(true, 1000) < 1000);
}

static void moveTests()
{
    Rig r(ARGS);
    r.msUntil(true, 1000);
    r.run(100);

    /* at every phase of the 100 ms idle status: never over before it started */
    for (int i = 0; i < 60; i++)
    {
        int32_t before = r.node->getPosMotorPosition(0);
        r.run(1 + i * 7 % 100);
        r.move(2, 50);
        r.run(400);
        CHECK(r.host.cmd.done && !r.host.cmd.error);
        CHECK(fabs(r.host.cmd.moved - 2.0) < 0.001 && r.node->getPosMotorPosition(0) == before + 200);
    }

    /* the direction changes, from a standstill */
    for (double mm : { 20.0, -20.0, -20.0, 20.0 })
    {
        r.move(mm, 50);
        r.run(1500);
        CHECK(r.host.cmd.done && !r.host.cmd.error && fabs(r.host.cmd.moved - mm) < 0.01);
    }

    /* feed-follow turns back while the motor runs: it brakes, turns and arrives */
    r.host.follow.enable = true;
    r.run(50);                              /* follows from the target it finds here */
    for (int dir = 1; dir >= -1; dir -= 2)
    {
        int32_t from = r.node->getPosMotorPosition(0);
        r.host.follow.target = dir * 100;
        r.run(500);
        CHECK(r.node->getPosMotorMoving(0) && abs(r.node->getPosMotorPosition(0) - from) > 1000);
        r.host.follow.target = 0;
        r.run(3000);
        CHECK(!r.node->getPosMotorMoving(0) && r.node->getPosMotorPosition(0) == from);
    }
    r.host.follow.enable = false;
    r.run(100);

    /* the target frame is lost */
    r.loseTargets = 1;
    r.move(5, 50);
    r.run(800);
    CHECK(r.host.cmd.done && !r.host.cmd.error && fabs(r.host.cmd.moved - 5.0) < 0.001);

    /* the target never arrives */
    r.loseTargets = 1000;
    r.move(5, 50);
    r.run(1500);
    CHECK(r.host.cmd.done && r.host.cmd.error && r.host.cmd.error_code == IO_ERR_LINK);
    r.loseTargets = 0;

    /* the stop is lost */
    r.move(1000, 20);
    r.loseStops = 1;
    r.host.abort = true;
    r.run(400);
    CHECK(r.loseStops == 0 && !r.node->getPosMotorMoving(0));
    CHECK(r.host.cmd.done && r.host.cmd.error);
    r.host.abort = false;

    /* E-stop */
    r.move(1000, 20);
    CHECK(r.node->getPosMotorMoving(0));
    r.host.enable = false;
    r.run(30);
    CHECK(!r.node->getPosMotorMoving(0) && r.host.connected);
}

/* two motors with one enable pin, on the firmware's own node logic */
static void parallelTest()
{
    std::vector<std::string> args = ARGS;
    args.push_back("--motor=rewind=PB_6,PB_5,PC_3:0:10:6.4:500");
    Rig r(args);
    r.msUntil(true, 1000);
    CHECK(r.host.connected && r.node->getModuleCount() == 5);
    r.run(100);
    auto start = [&] {
        r.host.cmd.motor = 10;
        r.host.cmd.distance = 400;
        r.host.cmd.speed = 60;
        r.host.cmd.stop_mode = 10;
        r.host.cmd.start = true;
        r.run(20);
        r.host.cmd.start = false;
        r.run(20);
        CHECK(r.host.cmd.done && !r.host.cmd.error);
    };
    start();
    r.move(-20, 60);
    r.run(100);
    CHECK(r.node->getPosMotorMoving(0) && r.node->getPosMotorMoving(1));
    r.run(1000);
    CHECK(r.host.cmd.done && !r.host.cmd.error && fabs(r.host.cmd.moved + 20) < 0.001);
    CHECK(r.node->getPosMotorMoving(1));
    r.run(8000);
    CHECK(!r.node->getPosMotorMoving(1) && r.node->getPosMotorPosition(1) == 2560);
    CHECK(r.host.motors[1].res_moved == 400 && !r.host.motors[1].res_error);

    for (int how = 0; how < 3; how++)
    {
        start();
        r.move(-100, 20);
        r.run(100);
        CHECK(r.node->getPosMotorMoving(0) && r.node->getPosMotorMoving(1));
        if (how == 0) r.host.abort = true;
        else if (how == 1) r.host.enable = false;
        else r.gone = true;
        r.run(600);
        CHECK(!r.node->getPosMotorMoving(0) && !r.node->getPosMotorMoving(1));
        CHECK(r.host.cmd.done && r.host.cmd.error && r.host.motors[1].res_error);
        r.host.abort = false;
        r.host.enable = true;
        r.gone = false;
        CHECK(r.msUntil(true, 1000) < 1000);
        r.run(100);
    }

    /* io_move_stop: brakes on the ramp, reports where it stands */
    int32_t from = r.node->getPosMotorPosition(1);
    start();
    r.run(1000);
    r.loseStops = 1;
    r.host.cmd.stop_mode = 30;
    r.host.cmd.start = true;
    r.run(20);
    r.host.cmd.start = false;
    r.run(1000);
    CHECK(r.host.cmd.done && !r.host.cmd.error && !r.node->getPosMotorMoving(1) && r.loseStops == 0);
    CHECK(fabs(r.host.cmd.moved - (r.node->getPosMotorPosition(1) - from) / 6.4) < 0.001 && r.host.cmd.moved < 200);
}

static void refusedTest()
{
    logged.clear();
    Rig r({ "--name=board1", "--input=pb0=PB_0:0" });          /* reserved in the simulated board */
    r.run(5000);
    CHECK(!r.host.connected && loggedCount("(PB_0) refused") == 1);
    CHECK(logged.size() == 1);
}

/* ---- the program, on a pseudo terminal ------------------------------- */

static std::map<std::string, void*> pins;
extern "C" {
int hal_init(const char*) { return 1; }
int hal_exit(int) { return 0; }
int hal_ready(int) { return 0; }
void* hal_malloc(long n) { return calloc(1, n); }
#define PIN(T, NAME) \
int hal_pin_##NAME##_newf(int, T** pin, int, const char* fmt, ...) \
{ char n[128]; va_list a; va_start(a, fmt); vsnprintf(n, sizeof(n), fmt, a); va_end(a); \
  *pin = (T*)calloc(1, sizeof(T)); pins[n] = (void*)*pin; return 0; }
PIN(hal_bit_t, bit) PIN(hal_float_t, float) PIN(hal_s32_t, s32) PIN(hal_u32_t, u32)
int io_board_main(int argc, char** argv);
void io_board_quit(void);
}

static int openPty(const std::string& link)
{
    int m = open("/dev/ptmx", O_RDWR | O_NOCTTY | O_NONBLOCK);
    int unlockIt = 0, n = 0;
    if (m < 0 || ioctl(m, TIOCSPTLCK, &unlockIt) || ioctl(m, TIOCGPTN, &n)) return -1;
    unlink(link.c_str());
    return symlink(("/dev/pts/" + std::to_string(n)).c_str(), link.c_str()) ? -1 : m;
}

static void programTest(const std::string& dir)
{
    std::string dev = dir + "/ttyNODE";
    std::atomic<int> fd(openPty(dev));
    std::atomic<bool> stop(false);
    if (fd < 0) { fprintf(stderr, "no pseudo terminal here, program test skipped\n"); return; }

    Wire wire;
    SimIo io;
    simIo = &io;
    CanNode node(&wire);
    std::thread board([&] {
        for (uint32_t ms = 1; !stop; ms++)
        {
            uint8_t b[256];
            int f = fd;
            ssize_t n = f >= 0 ? read(f, b, sizeof(b)) : 0;
            for (ssize_t i = 0; i < n; i++) wire.toNode.push_back(b[i]);
            node.service(ms);
            std::vector<uint8_t> out(wire.toHost.begin(), wire.toHost.end());
            wire.toHost.clear();
            if (f >= 0 && !out.empty() && write(f, out.data(), out.size()) < 0) {}
            usleep(1000);
        }
    });
    std::vector<std::string> args = ARGS;
    args.push_back("--serial=" + dev);
    std::thread program([&] {
        std::vector<char*> argv = { (char*)"io-board" };
        for (auto& a : args) argv.push_back((char*)a.c_str());
        io_board_main((int)argv.size(), argv.data());
    });
    auto until = [&](unsigned char want, int limit) {
        int ms = 0;
        while (ms < limit && (!pins.count("io-board1.slot-0.stop-ext") || *(hal_bit_t*)pins["io-board1.connected"] != want))
        { usleep(5000); ms += 5; }
        return ms;
    };
    usleep(100000);
    CHECK(until(1, 1500) < 1500);

    struct termios2 t;
    int s = open(dev.c_str(), O_RDWR | O_NOCTTY);
    CHECK(s >= 0 && ioctl(s, TCGETS2, &t) == 0 && t.c_ospeed == SERIAL_NODE_BAUD_DEFAULT);
    close(s);

    for (int i = 0; i < 3; i++)
    {
        int m = fd.exchange(-1);
        usleep(5000);
        unlink(dev.c_str());
        close(m);                               /* unplugged */
        CHECK(until(0, 500) < 500);
        usleep(300000);
        fd = openPty(dev);                      /* back, as another device */
        CHECK(until(1, 1500) < 1500);
    }
    io_board_quit();
    program.join();
    stop = true;
    board.join();
    close(fd);
}

int main(int, char** argv)
{
    if (!freopen("/dev/null", "w", stdout)) return 1;       /* the node's debug lines */
    srand(1);
    linkTests();
    moveTests();
    parallelTest();
    refusedTest();
    programTest(argv[1]);
    return fails ? 1 : 0;
}
