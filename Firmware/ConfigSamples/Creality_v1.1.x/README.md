# Creality v1.1.x (ATmega1284P) with Remora

The 8-bit mainboard of the Ender 3, Ender 5 and CR-10 (v1.1.2 ... v1.1.5,
"Melzi Creality"): ATmega1284P at 16 MHz, 5 V. Not an mbed board: its own
small firmware (`FirmwareSource/Remora-AVR`) and its own LinuxCNC component
(`LinuxCNC/Components/Remora-uart`), on a serial link at 500 kbaud instead of
SPI. The STM32 boards are not affected.

**State: written and PC tested, not run on a board yet.**

## What it does

Fixed functions, no `config.txt` (the board has no SD card the firmware can
use, and 16 KB RAM):

| LinuxCNC | Board |
|---|---|
| `remora.joint.0` ... `3` | X, Y, Z, E steppers (step generators at 20 kHz, up to 10 kHz steps) |
| `remora.joint.N.enable` | X / Y / E share one driver enable, Z has its own |
| `remora.SP.0` / `SP.1` / `SP.2` | hotend heater, bed heater (10 Hz PWM), part fan (244 Hz), in % |
| `remora.PV.0` / `PV.1` | hotend, bed temperature in °C (999: sensor error) |
| `remora.input.00` ... `02` | X, Y, Z endstop (pull up: a closed switch reads 0) |
| `remora.input.03` ... `06` | LCD header EXP1 pins 2, 6, 7, 8 (pull ups) |
| `remora.output.00` | EXP1 pin 1 (beeper) |

With 80 steps / mm (Ender 3, 16 microsteps on the board's drivers) 10 kHz is
125 mm/s per axis.

Without a command from LinuxCNC for 100 ms the board stops: drivers disabled,
heaters, fan and outputs off. The board also has its own heater limits as a
backup for LinuxCNC's control: the hotend goes off above about 280 °C, the bed
above about 126 °C, and each heater with an open or shorted thermistor
(`remora.heater-cut` shows it). The limits assume the stock 100k NTC (Beta
3950) with the 4.7k pull up, see `board.h`.

## Wiring: the LCD header

The link uses the LCD connector EXP1 (the stock display stays unplugged):

```
    EXP1 (looking at the board)       host (CB1 / Raspberry Pi header)
    pin 3  TX  (PD3) ──[1k]──┬────────  RX
                             [2k]
                              │
    pin 9  GND ───────────────┴───────  GND
    pin 5  RX  (PD2) ─────────────────  TX
```

- Host TX → EXP1 pin 5 directly: the AVR reads 3.3 V as high.
- EXP1 pin 3 → host RX through the divider, 1 kΩ from the board, 2 kΩ to GND:
  5 V becomes 3.3 V. **Never connect pin 3 directly**, the host's pins are not
  5 V tolerant.
- GND to GND. Keep the wires short (< 30 cm) and away from the motor cables.

The host needs a hardware UART that runs 500000 baud:

- Raspberry Pi: the PL011 UART on header pins 8 (TX) / 10 (RX),
  `/dev/ttyAMA0`, with `dtoverlay=disable-bt` and the serial console off
  (`raspi-config` → Interface → Serial: login shell no, hardware yes). The mini
  UART (`ttyS0`) is not suitable.
- CB1 / other Allwinner boards: a free UART enabled with its device tree
  overlay; the UART clock of 24 MHz divides to 500000 exactly. Not the one
  used as the Linux console.

### Without wiring: USB

The firmware also takes the link on the board's own USB port (CH340):
`serial_dev=/dev/ttyUSB0`. No wiring, but USB polls in 1 ms frames and can
stall now and then: the reply arrives later and less regularly than on the
header UART. Good for a first test.

## Flashing

Build (Linux / WSL with `gcc-avr`, `avr-libc`, `avrdude`):

```
make -C Firmware/FirmwareSource/Remora-AVR
```

or take `FirmwareBin/ATmega1284P/CREALITY_V1_1/firmware.hex`.

- **With a USBasp** (or an Arduino as ISP) on the 6 pin ISP header:
  `make -C Firmware/FirmwareSource/Remora-AVR flash-isp`. This erases the
  bootloader; Marlin goes back on the same way.
- **Over USB**, if the board has a bootloader (many v1.1.4 boards shipped
  without one): `make ... flash PORT=/dev/ttyUSB0`. Use Optiboot (MightyCore,
  1284P, 16 MHz, 115200): the old Sanguino bootloader hangs after a watchdog
  reset of the firmware.

The firmware turns the JTAG port off itself (PC2 ... PC5 are endstops and X
dir), the fuses stay as they are.

## Debug console

The USB port at 500000 baud (`picocom -b 500000 /dev/ttyUSB0`) prints a status
line every 2 s while the link is not on USB: commands received, bad frames,
timeouts, UART errors, step counts, inputs, ADC readings, the share of the CPU
in the step interrupt.

## LinuxCNC

```
sudo halcompile --install LinuxCNC/Components/Remora-uart/remora-uart.c
```

(`remoraUart.h` must be in the same folder). In the HAL file, as with
`remora-spi`, only the `loadrt` line differs:

```
loadrt remora-uart serial_dev=/dev/ttyAMA0

net user-enable-out     <= iocontrol.0.user-enable-out      => remora.SPI-enable
net user-request-enable <= iocontrol.0.user-request-enable  => remora.SPI-reset
net remora-status       <= remora.SPI-status                => iocontrol.0.emc-enable-in

addf remora.read            servo-thread
addf motion-command-handler servo-thread
addf motion-controller      servo-thread
addf remora.update-freq     servo-thread
addf remora.write           servo-thread
```

`LinuxCNC/ConfigSamples/ender3` works with that change; set the joint scales
to the board's steps per mm and the maximum velocities to 10 kHz / scale or
less.

Parameters: `serial_dev` (required), `PRU_base_freq` (20000, the firmware's),
`ctrl_type` (`p` / `v` per joint), `bad_reply_max` (10: servo periods without
a reply before `SPI-status` drops). Thermistors: `remora.PV.N.beta`, `.r0`,
`.t0`, `.pullup` (defaults 3950, 100000, 25, 4700).

Timing: command and reply take 0.5 ms each at 500 kbaud, the reply to a
command is read one or two servo periods later (1 ms servo period). The
position feedback is that much older than on SPI, the following error at
speed grows by about velocity × 2 ms: allow for it in `FERROR`. A period
without a reply is dead reckoned from the frequencies sent; `remora.link-missed`
and `remora.link-missed-run-max` count them. A reset of the board while
LinuxCNC runs drops `SPI-status` (E-stop): the motors were off for a moment.
