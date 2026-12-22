#ifndef BOARD_H
#define BOARD_H

/***********************************************************************
    Creality V4.3.1 (Ender-3 V2 Neo / Ender-3 Neo / Ender-3 Max Neo),
    STM32F103RET6, 8 MHz crystal, 512 KB flash behind Creality's 28 KB
    bootloader (firmware.bin on the SD card, renamed to a new name for
    every flash)

    Built as a serial IO node only (REMORA_SERIAL_NODE, node/nodeMain.cpp,
    drivers/can/CAN_PROTOCOL.md in serialFrame.h frames): the LinuxCNC host
    drives it over the USB port (USART1 PA9 / PA10 behind the CH340) with
    the io-board component, outside the realtime loop. The board has no
    pin configuration of its own: the host sends it ([io_board] in
    printer.cfg). Its pins, as Creality wires them:

      driver  step   dir    enable          (TMC2208 standalone)
      X       PC_2   PB_9   PC_3 (shared, active low, every driver)
      Y       PB_8   PB_7   PC_3
      Z       PB_6   PB_5   PC_3
      E       PB_4   PB_3   PC_3
      endstops  X PA_5, Y PA_6, Z PA_7 (filament sensors: pull up)
      probe     PB_1 (BLTouch signal), PB_0 (BLTouch servo)
      outputs   PA_1 hotend heater, PA_2 bed heater, PA_0 part fan (MOSFETs)
      analog    PC_5 hotend thermistor (TH0), PC_4 bed thermistor (TB): ADC
                channels with a pull-up to 3.3 V (4.7 kOhm) and an RC filter on
                the board, e.g. a buffer's Hall sensor. Feed the
                sensor from 3.3 V: the ADC takes 3.3 V at most.

    Some V4.3.1 boards carry a GD32F303RET6 in place of the STM32: the
    same pins and the same binary.
************************************************************************/

#define BOARD_NAME              "Creality-V4.3.1"

// the serial node link: USART1 behind the CH340, SERIAL_NODE_BAUD_DEFAULT (serialFrame.h)
#define NODE_LINK_TX            PA_9
#define NODE_LINK_RX            PA_10

// pins the node uses itself (CAN_PIN(port, pin) of canProtocol.h): the host's modules cannot have them
#define BOARD_NODE_RESERVED_PINS \
    CAN_PIN(0, 9), CAN_PIN(0, 10),      /* PA9 / PA10 the link (CH340) */ \
    CAN_PIN(3, 0), CAN_PIN(3, 1),       /* PD0 / PD1 8 MHz crystal */

#endif
