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
#define BOARD_LINK_SPI          , SPI4, PE_11              // SPI link to the host on EXP2: SPI, slave select pin

// config.txt upload over the SPI link while LinuxCNC is offline (drivers/sdUpload)
#define BOARD_SD_UPLOAD

// CAN hub for expansion nodes (CAN_PROTOCOL.md): FDCAN1 on PD0 (RX) / PD1 (TX), alternate
// function 9, on-board transceiver. The arguments of the family's CAN driver (canBusCreate)
#define BOARD_CAN               FDCAN1, GPIOD, 0, 1, GPIO_AF9_FDCAN1

// Pins the board itself uses: a module on one of them would make the MCU drive a line another
// driver already drives, or break the firmware's own link and console. config.txt is refused when
// a module names one.
#define BOARD_RESERVED_PINS \
    { "PE_11", "SPI link to the CM4 / Pi (CS, EXP2 pin 4)" },   { "PE_12", "SPI link to the CM4 / Pi (SCK, EXP2 pin 2)" }, \
    { "PE_13", "SPI link to the CM4 / Pi (MISO, EXP2 pin 1)" }, { "PE_14", "SPI link to the CM4 / Pi (MOSI, EXP2 pin 6)" }, \
    { "PD_0",  "CAN transceiver (RX)" },  { "PD_1", "CAN transceiver (TX)" }, \
    { "PB_12", "SD card (CS)" }, { "PB_13", "SD card (SCK)" }, { "PB_14", "SD card (MISO)" }, { "PB_15", "SD card (MOSI)" }, \
    { "PA_11", "USB" },          { "PA_12", "USB" }, \
    { "PA_13", "SWD" },          { "PA_14", "SWD" }, \
    { "PH_0",  "25 MHz crystal" }, { "PH_1", "25 MHz crystal" }, \
    { "PE_8",  "console UART (TX, EXP2 pin 7)" }, { "PE_7", "console UART (RX, EXP1 pin 1)" },

#endif
