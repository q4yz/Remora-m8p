/***********************************************************************
    Remora AMS node firmware (REMORA_AMS_NODE, AMS_PROTOCOL.md)

    A filament changer's board, driven by the LinuxCNC host over a serial
    line outside the realtime loop. The board knows nothing of the AMS:
    on every connect the host sends the motors, inputs and outputs
    ([ams] in printer.cfg), then runs moves on it. The protocol and the
    motion are AmsCore (portable, tested on the PC: Firmware/Tests/ams);
    this file is the mbed part: the UART, the GPIO and the step tick.

    The link is the board's AMS_LINK_TX / AMS_LINK_RX (board.h), by
    default the mbed console pins (CONSOLE_TX / RX): on the Creality
    V4.3.1 USART1 behind the CH340, /dev/ttyUSB0 on the host; on the
    Manta M8P V2 the console UART on EXP1 / EXP2. Nothing else is ever
    printed on it.
************************************************************************/

#include "mbed.h"
#include "configuration.h"
#if DEVICE_ANALOGIN
#include "hal/analogin_api.h"
#include "hal/pinmap.h"
#endif

#ifdef REMORA_AMS_NODE

#include "AmsCore.h"
#ifdef REMORA_HAS_TICK_TIMER
#include "tickTimer.h"
#endif

#ifndef AMS_LINK_TX
#define AMS_LINK_TX     CONSOLE_TX
#define AMS_LINK_RX     CONSOLE_RX
#endif
#ifndef AMS_BAUD
#define AMS_BAUD        115200
#endif
#ifndef AMS_TICK_HZ
#define AMS_TICK_HZ     40000           // step rate up to 20 kHz
#endif
#ifndef AMS_BOARD_NAME
#define AMS_BOARD_NAME  BOARD_NAME
#endif

#define AMS_MAX_PINS    40              // motors * 3 + inputs + outputs
#define AMS_ANALOG_PINS 4               // AMS_MAX_ANALOG

namespace {

// the board's own pins (link, SWD, crystal, BOARD_RESERVED_PINS): never for the host's modules
struct ReservedPin { const char* pin; const char* use; };
const ReservedPin reservedPins[] = {
#ifdef BOARD_RESERVED_PINS
    BOARD_RESERVED_PINS
#endif
    { "PA_13", "SWD" }, { "PA_14", "SWD" },
    { nullptr, nullptr }
};

// "PB_4" -> 0x14 without the protocol's parser (same encoding as PinName on STM32)
bool sameName(uint8_t pin, const char* name)
{
    uint8_t p;
    return amsParsePin(name, &p) && p == pin;
}

class MbedAmsIo : public AmsIo
{
public:
    bool pinExists(uint8_t pin) override
    {
        return pin != AMS_PIN_NONE && (pin >> 4) <= (CONFIG_PIN_LAST_PORT - 'A');
    }

    bool pinReserved(uint8_t pin) override
    {
        if (pin == (uint8_t)AMS_LINK_TX || pin == (uint8_t)AMS_LINK_RX) return true;
        for (const ReservedPin* r = reservedPins; r->pin; r++)
            if (sameName(pin, r->pin)) return true;
        return false;
    }

    void configureInput(uint8_t pin, uint8_t pull) override
    {
        gpio_t* g = slot(pin);
        if (!g) return;
        PinMode mode = pull == 1 ? PullUp : pull == 2 ? PullDown : PullNone;
        gpio_init_in_ex(g, (PinName)pin, mode);
    }

    void configureOutput(uint8_t pin, bool level) override
    {
        gpio_t* g = slot(pin);
        if (!g) return;
        if (g->pin == (PinName)pin && isOutput_[g - gpio_]) {
            gpio_write(g, level);
            return;
        }
        gpio_init_out_ex(g, (PinName)pin, level);
        isOutput_[g - gpio_] = true;
    }

    void release(uint8_t pin) override
    {
        releaseAnalog(pin);
        for (int i = 0; i < count_; i++) {
            if (pins_[i] != pin) continue;
            gpio_init_in_ex(&gpio_[i], (PinName)pin, PullNone);
            isOutput_[i] = false;
            pins_[i] = pins_[--count_];     // keep the list packed (main loop only: no tick then)
            gpio_[i] = gpio_[count_];
            isOutput_[i] = isOutput_[count_];
            return;
        }
    }

    void write(uint8_t pin, bool level) override
    {
        gpio_t* g = find(pin);
        if (g) gpio_write(g, level);
    }

    bool read(uint8_t pin) override
    {
        gpio_t* g = find(pin);
        return g ? gpio_read(g) != 0 : false;
    }

    // an ADC channel: only pins in the target's PinMap_ADC (mbed stops on any other)
    bool analogCapable(uint8_t pin) override
    {
#if DEVICE_ANALOGIN
        return pinmap_find_peripheral((PinName)pin, analogin_pinmap()) != (uint32_t)NC;
#else
        (void)pin;
        return false;
#endif
    }

    void configureAnalog(uint8_t pin) override
    {
#if DEVICE_ANALOGIN
        for (int i = 0; i < analogCount_; i++)
            if (analogPins_[i] == pin) return;
        if (analogCount_ >= AMS_ANALOG_PINS || !analogCapable(pin)) return;
        release(pin);                   // a GPIO before (another configuration): the ADC takes it
        analogin_init(&analog_[analogCount_], (PinName)pin);
        analogPins_[analogCount_++] = pin;
#else
        (void)pin;
#endif
    }

    float readAnalog(uint8_t pin) override
    {
#if DEVICE_ANALOGIN
        for (int i = 0; i < analogCount_; i++)
            if (analogPins_[i] == pin) return analogin_read(&analog_[i]);
#else
        (void)pin;
#endif
        return 0.0f;
    }

    // after CLEAR the channel goes back to a plain input (release())
    void releaseAnalog(uint8_t pin)
    {
#if DEVICE_ANALOGIN
        for (int i = 0; i < analogCount_; i++) {
            if (analogPins_[i] != pin) continue;
            // no analogin_free on most STM32 families: the GPIO init below takes the pin back
            analogPins_[i] = analogPins_[--analogCount_];
            analog_[i] = analog_[analogCount_];
            break;
        }
#else
        (void)pin;
#endif
    }

private:
    gpio_t* find(uint8_t pin)
    {
        for (int i = 0; i < count_; i++)
            if (pins_[i] == pin) return &gpio_[i];
        return nullptr;
    }

    gpio_t* slot(uint8_t pin)
    {
        gpio_t* g = find(pin);
        if (g || count_ >= AMS_MAX_PINS) return g;
        pins_[count_] = pin;
        isOutput_[count_] = false;
        return &gpio_[count_++];
    }

#if DEVICE_ANALOGIN
    analogin_t analog_[AMS_ANALOG_PINS];
    uint8_t analogPins_[AMS_ANALOG_PINS];
    int analogCount_ = 0;
#endif
    gpio_t gpio_[AMS_MAX_PINS];
    uint8_t pins_[AMS_MAX_PINS];
    bool isOutput_[AMS_MAX_PINS];
    int count_ = 0;
};

AmsCore* core = nullptr;

void amsTick()
{
    core->tick();
}

#ifndef REMORA_HAS_TICK_TIMER
// a family without a free timer of its own: mbed's ticker (coarser, enough for a feeder)
Ticker ticker;
#endif

void send(BufferedSerial& link, const char* text)
{
    if (text[0]) link.write(text, strlen(text));
}

}  // namespace

int main()
{
    Watchdog& watchdog = Watchdog::get_instance();
    watchdog.start(2000);

    // static: in RAM (.bss), not on the one small bare-metal stack
    static BufferedSerial link(AMS_LINK_TX, AMS_LINK_RX, AMS_BAUD);
    link.set_blocking(false);
    static MbedAmsIo io;
    static AmsCore amsCore(io, AMS_TICK_HZ, AMS_BOARD_NAME);
    core = &amsCore;

#ifdef REMORA_HAS_TICK_TIMER
    if (tickTimerStart(AMS_TICK_HZ, amsTick)) tickTimerRun(true);
#else
    ticker.attach(callback(amsTick), std::chrono::microseconds(1000000 / AMS_TICK_HZ));
#endif

    static char reply[AMS_REPLY_MAX + 4];
    static char rx[AMS_LINE_MAX + 2];
    int rxLen = 0;
    bool overflow = false;

    amsCore.bootLine(reply, sizeof(reply));
    send(link, reply);

    while (1) {
        watchdog.kick();
        uint32_t now = remoraMillis();

        char buf[32];
        ssize_t n = link.read(buf, sizeof(buf));
        for (ssize_t i = 0; i < n; i++) {
            char c = buf[i];
            if (c == '\n') {
                rx[rxLen] = '\0';
                if (!overflow && rxLen > 0) {
                    amsCore.line(rx, now, reply, sizeof(reply));
                    send(link, reply);
                }
                rxLen = 0;
                overflow = false;
            } else if (rxLen < AMS_LINE_MAX + 1) {
                rx[rxLen++] = c;
            } else {
                overflow = true;            // dropped whole, the host retries
            }
        }

        if (amsCore.poll(now, reply, sizeof(reply))) send(link, reply);
    }
}

#endif  // REMORA_AMS_NODE
