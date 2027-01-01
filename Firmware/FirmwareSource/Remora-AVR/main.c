/***********************************************************************
    Remora for 8-bit boards: Creality v1.1.x (ATmega1284P), board.h

    LinuxCNC (component remora-uart) sends a COMMAND every servo period
    over a UART at 500 kbaud (remoraUart.h), the board answers each with
    a REPLY. The link runs on the LCD header (USART1, EXP1 pins 3 / 5) or
    on the USB port (USART0, CH340): whichever the commands come in on.

    The step generators run in the Timer2 interrupt at 20 kHz
    (stepgen.c), everything else here in the main loop: commands, the
    thermistor ADC, the heater limits, the debug console.

    Debug console: the USB port at 500000 baud (e.g. picocom -b 500000
    /dev/ttyUSB0), a status line every 2 s while no link runs on USB.
************************************************************************/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <stdio.h>

#include "board.h"
#include "remoraUart.h"
#include "uart.h"
#include "stepgen.h"
#include "io.h"

#define CONSOLE_MS          2000
#define CONSOLE_QUIET_MS    1000            // no console on USB while link frames came in on it

// the reset cause, read before anything clears it; the watchdog is off before main() (a bootloader
// may leave it running after a watchdog reset)
static uint8_t resetCause __attribute__((section(".noinit")));
void earlyInit(void) __attribute__((naked, used, section(".init3")));
void earlyInit(void)
{
    resetCause = MCUSR;
    MCUSR = 0;
    wdt_disable();
}

static ruParser_t parser[2];
static uint32_t lastCommand;                // ms
static uint8_t linkUart = 0xFF;             // the UART of the last command, 0xFF: none yet
static uint32_t lastUsbFrame = 0x80000000UL;
static uint8_t timedOut = 1;                // off since the start, RU_ST_TIMEOUT in the first reply
static uint8_t resetReplies = 50;           // RU_ST_RESET in the first replies
static uint8_t enabled;

static uint32_t commands, replyDrops, timeouts;


// the console: printf into the USB TX buffer, dropped when it is full (never blocks)
static int consolePut(char c, FILE* f)
{
    (void)f;
    uint8_t b = (uint8_t)c;
    uartWrite(UART_USB, &b, 1);
    return 0;
}
static FILE console = FDEV_SETUP_STREAM(consolePut, NULL, _FDEV_SETUP_WRITE);


static void handleCommand(uint8_t u, const uint8_t* frame, uint32_t now)
{
    ruCommand_t c;
    ruUnpackCommand(frame, &c);

    enabled = c.enable & 0x0F;
    for (uint8_t i = 0; i < RU_JOINTS; i++) stepgenSet(i, (enabled & (1u << i)) ? c.freq[i] : 0);
    ioEnable(enabled);
    for (uint8_t i = 0; i < RU_PWMS; i++) ioPwm(i, c.duty[i]);
    ioOutputs(c.outputs);

    ruReply_t r;
    r.seq = c.seq;
    r.status = enabled;
    if (timedOut) r.status |= RU_ST_TIMEOUT;
    if (ioHeaterCut()) r.status |= RU_ST_HEATER_CUT;
    if (resetReplies)
    {
        resetReplies--;
        r.status |= RU_ST_RESET;
        if (resetCause & _BV(WDRF)) r.status |= RU_ST_WATCHDOG;
    }
    r.version = RU_VERSION;
    int32_t counts[RU_JOINTS];
    stepgenCounts(counts);
    for (uint8_t i = 0; i < RU_JOINTS; i++) r.count[i] = (uint32_t)counts[i];
    r.inputs = ioInputs();
    for (uint8_t i = 0; i < RU_ADCS; i++) r.adc[i] = ioAdc(i);

    uint8_t f[RU_REPLY_LEN];
    ruPackReply(&r, f);
    if (!uartWrite(u, f, RU_REPLY_LEN)) replyDrops++;  // the host reads slower than it sends

    timedOut = 0;
    lastCommand = now;
    linkUart = u;
    commands++;
}


static void serviceLink(uint32_t now)
{
    for (uint8_t u = 0; u < 2; u++)
    {
        int b;
        uint8_t budget = 64;
        while (budget-- && (b = uartRead(u)) >= 0)
        {
            if (!ruParserFeed(&parser[u], (uint8_t)b)) continue;
            if (u == UART_USB) lastUsbFrame = now;
            handleCommand(u, parser[u].frame, now);
        }
    }

    // LinuxCNC gone: everything stops
    if (!timedOut && (now - lastCommand) > RU_TIMEOUT_MS)
    {
        timedOut = 1;
        timeouts++;
        enabled = 0;
        stepgenStop();
        ioOff();
    }
}


static void serviceConsole(uint32_t now)
{
    static uint32_t last;
    if ((now - last) < CONSOLE_MS) return;
    last = now;
    if ((now - lastUsbFrame) < CONSOLE_QUIET_MS) return;     // the link runs on USB

    int32_t c[RU_JOINTS];
    stepgenCounts(c);
    fprintf(&console, "\r\nRemora %s, up %lu s, base %u Hz (interrupt %u %%)\r\n", BOARD_NAME,
            (unsigned long)(now / 1000), STEPGEN_BASE_FREQ, stepgenLoad());
    fprintf(&console, "link %s: %lu commands, %u bad, %lu timeouts, %lu replies dropped, "
            "UART errors usb %u header %u, %s\r\n",
            linkUart == UART_HEADER ? "header" : linkUart == UART_USB ? "USB" : "none",
            (unsigned long)commands, parser[0].bad + parser[1].bad, (unsigned long)timeouts,
            (unsigned long)replyDrops, uartErrors(UART_USB), uartErrors(UART_HEADER),
            timedOut ? "stopped (no commands)" : "running");
    fprintf(&console, "steps %ld %ld %ld %ld, enabled 0x%x, inputs 0x%02x, ADC hotend %u bed %u, heater cut 0x%x\r\n",
            (long)c[0], (long)c[1], (long)c[2], (long)c[3], enabled, ioInputs(),
            ioAdcRaw(IO_ADC_HOTEND), ioAdcRaw(IO_ADC_BED), ioHeaterCut());
}


int main(void)
{
    // JTAG off (written twice within 4 cycles): PC2 ... PC5 are endstops and X dir
    MCUCR = _BV(JTD);
    MCUCR = _BV(JTD);

    ioInit();
    uartInit();
    stepgenInit();
    ruParserInit(&parser[0], RU_TYPE_CMD, RU_CMD_LEN);
    ruParserInit(&parser[1], RU_TYPE_CMD, RU_CMD_LEN);
    sei();

    fprintf(&console, "\r\nRemora %s, link version %u at %lu baud, reset cause 0x%02x\r\n", BOARD_NAME,
            RU_VERSION, (unsigned long)RU_BAUD, resetCause);

    wdt_enable(WDTO_250MS);
    while (1)
    {
        wdt_reset();
        uint32_t now = stepgenMillis();
        serviceLink(now);
        ioService();
        serviceConsole(now);
    }
}
