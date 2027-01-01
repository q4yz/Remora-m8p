#ifndef BOARD_H
#define BOARD_H

/***********************************************************************
    BTT Manta M8P V2.0 (STM32H723ZET6)

    What main.cpp needs to know about this board (PORTING.md): the SD
    card, the SPI link to the LinuxCNC host and what else the board
    has. The MCU family's part is TARGET_STM32H7/family.h.
************************************************************************/

#define BOARD_NAME              "BTT Manta M8P V2.0"

#define BOARD_SD_SPI_PINS       PB_15, PB_14, PB_13, PB_12  // SD card (SPI2, its own bus): mosi, miso, sclk, cs
// SPI link to the host: SPI, slave select pin. Default on EXP2 (SPI4); the build
// MANTA8_V2_SPI_HEADER (-D BOARD_LINK_SPI_HEADER=1) takes it on the board's "SPI" header next to
// the core board socket instead (SPI3: CS PA15, SCK PC10, MISO PC11, MOSI PC12)
#if BOARD_LINK_SPI_HEADER
#define BOARD_LINK_SPI          , SPI3, PA_15
#define BOARD_LINK_PINS \
    { "PA_15", "SPI link to the CM4 / Pi (CS, SPI header)" },   { "PC_10", "SPI link to the CM4 / Pi (SCK, SPI header)" }, \
    { "PC_11", "SPI link to the CM4 / Pi (MISO, SPI header)" }, { "PC_12", "SPI link to the CM4 / Pi (MOSI, SPI header)" },
#else
#define BOARD_LINK_SPI          , SPI4, PE_11
#define BOARD_LINK_PINS \
    { "PE_11", "SPI link to the CM4 / Pi (CS, EXP2 pin 4)" },   { "PE_12", "SPI link to the CM4 / Pi (SCK, EXP2 pin 2)" }, \
    { "PE_13", "SPI link to the CM4 / Pi (MISO, EXP2 pin 1)" }, { "PE_14", "SPI link to the CM4 / Pi (MOSI, EXP2 pin 6)" },
#endif

// config.txt upload over the SPI link while LinuxCNC is offline (drivers/sdUpload)
#define BOARD_SD_UPLOAD

// CAN hub for expansion nodes (CAN_PROTOCOL.md): FDCAN1 on PD0 (RX) / PD1 (TX), alternate
// function 9, on-board transceiver. The arguments of the family's CAN driver (canBusCreate)
#define BOARD_CAN               FDCAN1, GPIOD, 0, 1, GPIO_AF9_FDCAN1

// Pins the board itself uses: a module on one of them would make the MCU drive a line another
// driver already drives, or break the firmware's own link and console. config.txt is refused when
// a module names one.
#define BOARD_RESERVED_PINS \
    BOARD_LINK_PINS \
    { "PD_0",  "CAN transceiver (RX)" },  { "PD_1", "CAN transceiver (TX)" }, \
    { "PB_12", "SD card (CS)" }, { "PB_13", "SD card (SCK)" }, { "PB_14", "SD card (MISO)" }, { "PB_15", "SD card (MOSI)" }, \
    { "PA_11", "USB" },          { "PA_12", "USB" }, \
    { "PA_13", "SWD" },          { "PA_14", "SWD" }, \
    { "PH_0",  "25 MHz crystal" }, { "PH_1", "25 MHz crystal" }, \
    { "PA_9",  "console UART (USART1 TX, to the core board's UART / TFT header)" }, \
    { "PA_10", "console UART (USART1 RX, from the core board's UART / TFT header)" },

// The serial IO node build (MANTA8_V2_IO_BOARD) keeps its host link on UART7, EXP2 pin 7 (PE8, TX) / EXP1 pin 1 (PE7, RX),
// a USB-serial adapter; the console (PA9 / PA10) goes to the core board
#define NODE_LINK_TX            PE_8
#define NODE_LINK_RX            PE_7

// pins the node keeps from the host's modules (CAN_PIN(port, pin) of canProtocol.h)
#define BOARD_NODE_RESERVED_PINS \
    CAN_PIN(4, 8), CAN_PIN(4, 7),       /* PE8 / PE7 the link */ \
    CAN_PIN(3, 0), CAN_PIN(3, 1),       /* PD0 / PD1 CAN transceiver */ \
    CAN_PIN(0, 11), CAN_PIN(0, 12),     /* PA11 / PA12 USB */ \
    CAN_PIN(0, 13), CAN_PIN(0, 14),     /* PA13 / PA14 SWD */ \
    CAN_PIN(7, 0), CAN_PIN(7, 1),       /* PH0 / PH1 crystal */

#endif
