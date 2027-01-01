#ifndef BOARD_H
#define BOARD_H

/***********************************************************************
    BTT Octopus V1.1 and Octopus Pro with the STM32F429ZG: the same board as
    the F446 version (TARGET_OCTOPUS_446), one firmware for both boards

    What main.cpp needs to know about this board (PORTING.md): the SD
    card, the SPI link to the LinuxCNC host and what else the board
    has. The MCU family's part is TARGET_<FAMILY>/family.h.
************************************************************************/

#define BOARD_NAME              "BTT Octopus / Octopus Pro (STM32F429)"

#define BOARD_SD_SDIO                               // SD card on SDIO
// SPI link to the host on SPI1, hardware NSS: PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI (EXP2 / SPI header)
#define BOARD_LINK_SPI          , SPI1, PA_4

// the SD card is released after config.txt is read: its DMA disturbs the SPI slave DMA on the STM32F4
#define BOARD_SD_RELEASE

// config.txt upload over the SPI link while LinuxCNC is offline (drivers/sdUpload)
#define BOARD_SD_UPLOAD

// CAN hub for expansion nodes (EBB42, SB2209; CAN_PROTOCOL.md): CAN1 on PD0 (RX) / PD1 (TX), alternate
// function 9, the on-board transceiver. The arguments of the family's CAN driver (canBusCreate)
#define BOARD_CAN               CAN1, GPIOD, 0, 1, GPIO_AF9_CAN1

// Pins the board itself uses: config.txt is refused when a module names one (two outputs driving
// each other, or the firmware's own link and console broken). Console: USART1, the TFT header
#define BOARD_RESERVED_PINS \
    { "PA_4",  "SPI link to the CB1 / Pi (CS)" },   { "PA_5",  "SPI link to the CB1 / Pi (SCK)" }, \
    { "PA_6",  "SPI link to the CB1 / Pi (MISO)" }, { "PA_7",  "SPI link to the CB1 / Pi (MOSI)" }, \
    { "PC_8",  "SD card (D0)" },  { "PC_9",  "SD card (D1)" },  { "PC_10", "SD card (D2)" }, \
    { "PC_11", "SD card (D3)" },  { "PC_12", "SD card (CLK)" }, { "PD_2",  "SD card (CMD)" }, \
    { "PD_0",  "CAN transceiver (RX)" }, { "PD_1", "CAN transceiver (TX)" }, \
    { "PA_11", "USB" },           { "PA_12", "USB" }, \
    { "PA_13", "SWD" },           { "PA_14", "SWD" }, \
    { "PH_0",  "crystal" }, { "PH_1", "crystal" }, \
    { "PA_9",  "console UART (TX)" }, { "PA_10", "console UART (RX)" },

// Serial IO node build (OCTOPUS_429_IO_BOARD, REMORA_SERIAL_NODE): the host link on USART1, the TFT header,
// through a 3.3 V USB-serial adapter. The node has no console.
#define NODE_LINK_TX            PA_9
#define NODE_LINK_RX            PA_10

// pins the node keeps from the host's modules (CAN_PIN(port, pin) of canProtocol.h)
#define BOARD_NODE_RESERVED_PINS \
    CAN_PIN(0, 9), CAN_PIN(0, 10),      /* PA9 / PA10 the link */ \
    CAN_PIN(3, 0), CAN_PIN(3, 1),       /* PD0 / PD1 CAN transceiver */ \
    CAN_PIN(0, 11), CAN_PIN(0, 12),     /* PA11 / PA12 USB */ \
    CAN_PIN(0, 13), CAN_PIN(0, 14),     /* PA13 / PA14 SWD */ \
    CAN_PIN(7, 0), CAN_PIN(7, 1),       /* PH0 / PH1 crystal */

#endif
