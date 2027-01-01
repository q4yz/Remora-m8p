# remora-uart

HAL component for 8-bit Remora boards on a serial port at 500 kbaud
(`remoraUart.h`, a copy of `Firmware/FirmwareSource/Remora-AVR/remoraUart.h`,
the PC test `Firmware/Tests/avr` checks that both are the same). Board:
Creality v1.1.x with the ATmega1284P, see
`Firmware/ConfigSamples/Creality_v1.1.x/README.md` for wiring, flashing and
the HAL file.

```
sudo halcompile --install remora-uart.c
loadrt remora-uart serial_dev=/dev/ttyAMA0
```

uspace (PREEMPT_RT) only: the serial port is a Linux tty, read and written
without blocking from the servo thread.

The pins have the names of `remora-spi` (`remora.joint.N.*`, `remora.SP.N`,
`remora.PV.N`, `remora.input.NN`, `remora.output.NN`, `remora.SPI-enable`,
`-reset`, `-status`), plus:

| Pin | |
|---|---|
| `remora.heater-cut` | the board's own heater limit cut a heater |
| `remora.PV.N.adc` | thermistor ADC reading, 0 ... 65535 |
| `remora.link-missed` | servo periods without a reply |
| `remora.link-missed-run-max` | the longest run of them |
| `remora.SPI-bad-count` | frames with a wrong CRC |
| `remora.SPI-transfer-errors` | commands the serial port did not take |
