# BTT Manta M8P V2.0 (STM32H723ZET6)

Firmware target `MANTA8_V2`:

```
bash Firmware/build.sh MANTA8_V2
```

The binary is in `Firmware/FirmwareBin/STM32H723/BTT_MANTA_M8P_V2/firmware.bin`
(`BTT_MANTA_M8P_V2_DEBUG`: the same with the debug console output;
`BTT_MANTA_M8P_V2_SPI_HEADER`: the link on the "SPI" header instead of EXP2, see below,
`BTT_MANTA_M8P_V2_SPI_HEADER_DEBUG` the same with the debug output). Copy it to
the root of the **MCU** micro SD card (the slot next to the MCU, not the CM4
card) together with `config.txt`, and press reset. The BTT bootloader flashes it
and renames it to `FIRMWARE.CUR`.

The M8P **V1.0 / V1.1** (STM32G0B1) is a different board: `BTT_Manta_M8P`.

**Not yet run on hardware.** Check the console output and the step pulses with a
scope before the first move.

## Board facts used by the firmware

| | |
|---|---|
| MCU | STM32H723ZET6, Cortex-M7 with FPU, run at 400 MHz (550 MHz needs an option bit the BTT bootloader does not set) |
| Clock | 25 MHz crystal (HSE), PLL to 400 MHz; AHB 200, APB 100, timers 200 MHz |
| Bootloader | 128 KiB, application at `0x08020000` |
| MCU SD card | SPI2 PB13 / PB14 / PB15, CS PB12 (its own bus) |
| Remora SPI link | SPI4 on the EXP2 header, NSS PE11 |
| Debug console | USART1, 115200 baud: TX PA9, RX PA10 — on the board wired to the core board's UART (a CB1: `/dev/ttyS0`; stop `serial-getty@ttyS0` first) and on the TFT header |
| CAN | FDCAN1 PD0 (RX) / PD1 (TX), on-board transceiver, 25 MHz kernel clock |
| Thread timers | base TIM6, servo TIM7; step timer TIM24, TMC UART tick TIM12, mbed microsecond ticker TIM5 |
| Memory | data cache off, heap in AXI SRAM: every DMA buffer is reachable by DMA1 / DMA2 |

## Wiring the Raspberry Pi / CM4 to EXP2

As on the V1: the CM4 on the M8P is not connected to the MCU by SPI on the
board, the link is made with jumper wires from the CM4 40-pin GPIO header to
EXP2. The EXP2 pin numbers are the same as on the V1, the MCU pins are new.

| Signal | CM4 40-pin header | M8P EXP2 | MCU pin |
|---|---|---|---|
| MOSI (GPIO10) | 19 | 6 | PE14 |
| MISO (GPIO9) | 21 | 1 | PE13 |
| SCLK (GPIO11) | 23 | 2 | PE12 |
| CE0 (GPIO8) | 24 | 4 | PE11 |
| Reset (GPIO25) | 22 | 3 | PE15 |
| GND | 25 | 9 | GND |

EXP2 pin 8 is the MCU hardware reset, leave it unconnected. Remove any display
from EXP1/EXP2. Keep the wires short and start with a low SPI clock:

```
loadrt remora-spi SPI_clk_div=64 PRU_base_freq=40000 ...
```

### With a BTT CB1

The CB1's header pins 24 (CE0) and 22 (GPIO25) are not connected: chip select
and reset go to free GPIOs (see `LinuxCNC/Components/Remora-spi/README.md`).

| Signal | CB1 header | M8P EXP2 |
|---|---|---|
| MOSI | 19 (PH7) | 6 |
| MISO | 21 (PH8) | 1 |
| SCLK | 23 (PH6) | 2 |
| Chip select | 15 (PC10) | 4 |
| Reset | 13 (PC12) | 3 |
| GND | 25 | 9 |

```
loadrt remora-spi PRU_base_freq=40000 SPI_freq=1000000 spi_cs_pin=PC10 reset_pin=PC12
```

Header pin 17 is 3.3 V, not a GPIO. On a CB1 V2.1 port C runs at 1.8 V: use
two free 3.3 V GPIOs on another port there.

### Link on the "SPI" header instead of EXP2

Firmware target `MANTA8_V2_SPI_HEADER` (`FirmwareBin/STM32H723/BTT_MANTA_M8P_V2_SPI_HEADER/firmware.bin`)
takes the link on the board's 8-pin "SPI" header next to the core board socket
(SPI3) and leaves EXP2 free. Same host side: the Pi's SPI0.

| Signal | CM4 40-pin header | M8P SPI header | MCU pin |
|---|---|---|---|
| MOSI (GPIO10) | 19 | PC12 | PC12 (SPI3 MOSI) |
| MISO (GPIO9) | 21 | PC11 | PC11 (SPI3 MISO) |
| SCLK (GPIO11) | 23 | PC10 | PC10 (SPI3 SCK) |
| CE0 (GPIO8) | 24 | PA15 | PA15 (SPI3 NSS) |
| GND | 25 | GND | GND |

The header has no spare pin for the reset: wire GPIO25 to another free pin and
put that pin in `config.txt`'s "Reset Pin" (`board_reset_pin` in Kutter),
e.g. PE15 (EXP2 pin 3, free with this build), PD15 (RGB header) or PD13 / PD12
(probe header). With this build PA15 / PC10 / PC11 / PC12 are reserved and
PE11 ... PE14 are free.

## As an IO board

Firmware target `MANTA8_V2_IO_BOARD` (`FirmwareBin/STM32H723/BTT_MANTA_M8P_V2_IO_BOARD/firmware.bin`): the
board as a serial IO board for LinuxCNC's `io-board` component instead of the main board. Link at
250000 baud through a 3.3 V USB-serial adapter: TX PE8 (EXP2 pin 7), RX PE7 (EXP1 pin 1), GND. No
`config.txt`, the host sends the pins. Not yet run on hardware.

## Stepper drivers

| Driver | Step | Dir | Enable | UART / CS | Endstop |
|---|---|---|---|---|---|
| M1 | PE6 | PE5 | PC14 | PC13 | M1-STOP PF4 |
| M2 | PE2 | PE1 | PE4 | PE3 | M2-STOP PF3 |
| M3 | PB8 | PB7 | PE0 | PB9 | M3-STOP PF2 |
| M4 | PB4 | PB3 | PB6 | PB5 | M4-STOP PF1 |
| M5 | PG13 | PG12 | PG15 | PG14 | M5-STOP PF0 |
| M6 | PG9 | PD7 | PG11 | PG10 | M6-STOP PC15 |
| M7 | PD4 | PD3 | PD6 | PD5 | |
| M8 | PC7 | PC8 | PD2 | PC6 | |

Driver SPI (TMC5160 / TMC2240): SCK PG8, MISO PG7, MOSI PG6. Enable pins are
active low, which is what the Remora stepgen drives.

## Heaters, thermistors, fans and other I/O

| | Pin | | Pin |
|---|---|---|---|
| HB (bed) | PF5 | THB | PB1 |
| HE0 | PA0 | TH0 | PB0 |
| HE1 | PA1 | TH1 | PC5 |
| HE2 | PA3 | TH2 | PC4 |
| HE3 | PA5 | TH3 | PA7 |
| FAN0 | PF7 | FAN1 | PF9 |
| FAN2 | PF6 | FAN3 | PF8 |
| FAN4 | PA4 | FAN5 | PA6 (tach PC2) |
| Probe | PD13 | Servo | PD12 |
| PS-ON | PD14 | RGB (WS2812) | PD15 |
| ADC1 | PF10 | ADC2 | PC0 |

The thermistors are on ADC1 (16 bit); the internal temperature sensor on ADC3.

The RGB header PD15 is TIM4 channel 4: an `RGB` module drives a WS2812 /
SK6812 chain there (TIM4 update DMA on DMA2 stream 4). A hardware PWM module
must not use TIM4 then.

## MCU over temperature shutdown

As on the other boards (see `BTT_Manta_M8P/README.md`): the internal
temperature sensor is read 10 times a second, shutdown at 90 degC, warning at
80 degC.

Pin data: BTT Manta M8P V2.0 schematic (github.com/bigtreetech/Manta-M8P) and
the Klipper sample config `generic-bigtreetech-manta-m8p-v2.0.cfg`.
