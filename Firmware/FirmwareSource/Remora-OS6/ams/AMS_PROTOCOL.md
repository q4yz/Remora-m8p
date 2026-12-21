# Remora AMS node protocol

An **AMS node** is a Remora board that drives a filament changer (AMS: one feed
motor per slot, filament sensors, a few outputs) for the LinuxCNC host
**outside the realtime loop**. The host (LinuxCNC_UI's machine backend, from
`[ams]` in `printer.cfg`) talks to it over a serial line; the board has no
configuration of its own: on every connect the host sends the motors, inputs
and outputs, then runs moves on it. One firmware for every board
(`REMORA_AMS_NODE`), only the link's pins differ (`board.h`).

The node makes the step pulses itself (a fixed rate tick, `AMS_TICK_HZ`) with
a trapezoidal speed profile, so a move is one command and the host's timing
does not matter.

## Link

- UART, 8N1, `AMS_BAUD` (115200). The pins are the board's (`AMS_LINK_TX` /
  `AMS_LINK_RX` in `board.h`), e.g. the Creality V4.3.1's USART1 (PA9 / PA10)
  behind its USB-serial chip: `/dev/ttyUSB0` on the host.
- ASCII lines ending in `\n` (a `\r` before it is ignored), at most 120
  characters. Fields separated by one or more spaces.

## Lines

Host → node:

```
<seq> <COMMAND> [arguments] *<XX>
```

Node → host:

```
<seq> ok [values] *<XX>
<seq> err <code> <text> *<XX>
! <event> [values] *<XX>
```

- `seq` 0 ... 255, the host counts up for every new command. The same `seq`
  again (a retry after a lost reply) gets the previous reply again, the
  command is **not** run twice.
- `*XX`: two hex digits, the XOR of every byte before the space in front of
  `*`. A line with a wrong checksum is ignored (the host retries). Without
  `*XX` only the read-only commands `HELLO` and `STATUS` are accepted (typing
  in a terminal).
- `!` lines come unasked: `! boot ams <version> <board>` after a reset,
  `! safe` when the host went silent (see Watchdog).

Error codes: `syntax`, `checksum`, `state` (not allowed in this state),
`index`, `pin` (no such pin / reserved / used twice), `busy` (motor moving),
`config` (`COMMIT` rejected), `gate` (the enable input is off), `unknown`
(command).

Protocol version 2 adds `GATE`, `ADC` and `FOLLOW`, the state `gated`, the
events `! gated` / `! ungated` / `! follow <i> limit`, the motor flags 3 and 4
and the analog values in `STATUS`. A version 1 host never sends them and reads
everything else as before.

## States

| State | Meaning |
|---|---|
| `boot` | no configuration (after reset or `CLEAR`) |
| `config` | receiving `MOTOR` / `INPUT` / `OUTPUT`, not applied yet |
| `run` | configured, moves allowed |
| `safe` | the host went silent: motors stopped and disabled, outputs at their safe level |
| `gated` | `run`, but the `GATE` input is off (the host's E-stop): motors stopped and disabled, no move starts |

From `safe` the next valid command brings the node back to `run`; the motors
stay disabled until a `MOVE` or `ENABLE`.

## Commands

Pins are written as in `config.txt`: `PB_4`, `PC_13` (port `A` ... `K`,
number 0 ... 15), `-` for none.

| Command | Arguments | Reply values |
|---|---|---|
| `HELLO` | – | `ams <protocol> <board> <state>` |
| `CLEAR` | – | – (state `boot`, every pin released) |
| `MOTOR` | `<i> <step> <dir> <enable> <flags>` | – (state `config`) |
| `INPUT` | `<i> <pin> <flags>` | – |
| `OUTPUT` | `<i> <pin> <flags>` | – |
| `COMMIT` | – | `<motors> <inputs> <outputs>` (state `run`) |
| `ENABLE` | `<i> <0\|1>` | – |
| `MOVE` | `<i> <steps> <speed> <accel> [<input> <level>]` | – |
| `STOP` | `<i>` | – (decelerates) |
| `HALT` | – | – (every motor stops at once and is disabled) |
| `SET` | `<i> <0\|1>` | – |
| `GATE` | `<pin> <flags>` | – (configuration, protocol 2) |
| `ADC` | `<i> <pin>` | – (configuration, protocol 2) |
| `FOLLOW` | `<i> <source> <setpoint> <band> <speed> <accel> <limit>` / `<i> 0` | – (protocol 2) |
| `STATUS` | – | see below |

- `MOTOR` flags: bit 0 invert direction, bit 1 enable active high (default:
  active low, as on every stepper driver). Motors may share one enable pin (the
  Creality V4.3.1 has one for all four drivers): it is on while any of its
  motors is enabled.
- `INPUT` flags: bit 0 invert, bits 1-2 pull (0 none, 1 up, 2 down).
- `OUTPUT` flags: bit 0 invert, bit 1 safe level high.
- `MOVE`: `steps` signed (direction), `speed` steps/s, `accel` steps/s² (0:
  start at full speed). With `<input> <level>` the motor stops at once when
  input `<input>` reads `<level>` (after invert): "feed until the sensor sees
  the filament". The motor is enabled by the move. A move on a moving motor is
  `busy`.
- At most 8 motors, 16 inputs, 8 outputs, 4 analog channels; a step rate up
  to half the tick.
- `GATE`: an input (flags as `INPUT`) that must be on for anything to move,
  e.g. the host's E-stop chain on a wire (`[ams] enable_input`). While it is
  off every motor stops at once and is disabled, `MOVE`, `ENABLE <i> 1` and
  `FOLLOW` answer `err gate`, and `STATUS` / `HELLO` show `gated`. The node
  checks it every millisecond. Active high: a cut wire or a dead host board
  stops the AMS too.
- `ADC`: an analog channel on a pin with an ADC (`config` error otherwise),
  read every millisecond, filtered (~5 ms), reported as 0 ... 1 in `STATUS`.
  The ADC takes 3.3 V at most.
- `FOLLOW`: the motor feeds as a buffer sensor asks, closed on the node (no
  host latency). `source` `A<n>` (analog channel n) or `I<n>` (input n:
  on = feed at full speed). Analog: the demand is `(value - setpoint) / band`
  (setpoint and band in 1/10000; a negative band for a sensor that reads low
  under tension), clamped to 0 ... 1 (it only feeds, never pulls back), the
  speed `demand * speed` steps/s, ramped by `accel` steps/s² (0: at once).
  `limit` > 0: fed this many steps at full demand (≥ 0.95) without the
  sensor coming back: the motor stops, `! follow <i> limit` (a jam or the
  spool ran out); 0 no limit. `FOLLOW <i> 0`, `STOP`, `ENABLE <i> 0`, `HALT`,
  the gate and the watchdog end it. A `MOVE` on a following motor is `busy`.

`STATUS`:

```
<seq> ok <state> <inputs> <outputs> <motor 0> <motor 1> ... *XX
```

`inputs` / `outputs` hex bit masks (bit `i` = input / output `i`, after
invert), each motor `<position>:<flags>`: position in steps since `COMMIT`,
flags bit 0 moving, 1 enabled, 2 the last move ended on its input, 3
following (protocol 2), 4 its `FOLLOW` hit the limit (protocol 2). After the
motors each analog channel as `a<i>:<value>`, the value 0 ... 10000 (protocol
2).

## Watchdog

While in `run`, a node that gets no valid command for `AMS_HOST_TIMEOUT_MS`
(1000 ms) goes to `safe` and sends `! safe`. The host polls `STATUS` several
times a second, so this only happens when the host or the link is gone.

## Example

```
0 HELLO                            0 ok ams 2 Creality-V4.3.1 boot *XX
1 CLEAR *XX                        1 ok *XX
2 MOTOR 0 PC_2 PB_9 PC_3 1 *XX     2 ok *XX
3 INPUT 0 PA_5 3 *XX               3 ok *XX
4 COMMIT *XX                       4 ok 1 1 0 *XX
5 MOVE 0 40000 8000 20000 0 1 *XX  5 ok *XX          feed until input 0 is on
6 STATUS *XX                       6 ok run 1 0 12345:7 *XX
```

## Boards and flashing

The node firmware is `ams/amsMain.cpp` (mbed: the UART, the GPIO, the step
tick) around `ams/AmsCore.cpp` (the protocol and the motion, tested on the PC:
`sh Firmware/Tests/ams/run.sh`). Any Remora target can be built as an AMS node
with `-D REMORA_AMS_NODE=1`; the link is `AMS_LINK_TX` / `AMS_LINK_RX` from
`board.h`, else the board's console pins.

| Build (`Firmware/build.sh`) | Board | Link | Binary |
|---|---|---|---|
| `CREALITY_V431` | Creality V4.3.1 (Ender-3 V2 Neo, STM32F103RE / GD32F303RE) | USB (CH340, USART1 PA9 / PA10): `/dev/ttyUSB0` | `FirmwareBin/STM32F103/CREALITY_V431_AMS/firmware.bin` |
| `MANTA8_V2_AMS` | BTT Manta M8P V2.0 | UART7 PE8 (TX) / PE7 (RX) on EXP2 / EXP1, a USB-serial adapter (`AMS_LINK_TX` / `RX`; the console is PA9 / PA10) | `FirmwareBin/STM32H723/BTT_MANTA_M8P_V2_AMS/firmware.bin` |

Creality V4.3.1: copy `firmware.bin` to the SD card **under a name it has never
had on this board** (the bootloader skips a file name it already flashed, e.g.
`ams-001.bin`, `ams-002.bin`), power on, wait 20 s. The firmware starts at
0x08007000 behind Creality's bootloader. The drivers share one enable pin
(PC_3): give every motor `PC_3` as enable. The pins are listed in
`TARGET_CREALITY_V431/board.h`.

The step tick runs at `AMS_TICK_HZ` (40 kHz, steps up to 20 kHz per motor) on
the family's tick timer (`REMORA_HAS_TICK_TIMER`: STM32F1 TIM7, F4 TIM7, G0
TIM6, H7 TIM12), else on mbed's `Ticker`.
