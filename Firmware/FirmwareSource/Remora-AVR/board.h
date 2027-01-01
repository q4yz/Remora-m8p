#ifndef BOARD_H
#define BOARD_H

/***********************************************************************
    Creality v1.1.x (Melzi Creality: Ender 3, Ender 5, CR-10, v1.1.2 ...
    v1.1.5), ATmega1284P at 16 MHz, 5 V. Pins from Marlin
    (pins_MELZI_CREALITY.h -> pins_SANGUINOLOLU_11/12.h, Sanguino
    numbering D0-7 PB, D8-15 PD, D16-23 PC, D24-31 PA7 ... PA0).

    Fixed functions, no config.txt: the board has no SD card the firmware
    could use and 16 KB RAM.

        joint 0 X   step PD7, dir PC5, enable PD6 (shared X / Y / E, low = on)
        joint 1 Y   step PC6, dir PC7
        joint 2 Z   step PB3, dir PB2, enable PA5
        joint 3 E   step PB1, dir PB0
        inputs      0 X stop PC2, 1 Y stop PC3, 2 Z stop PC4 (pull ups),
                    3 ... 6 the LCD header EXP1: 3 PC0 (ENC, pin 2), 4 PA1 (pin 6),
                    5 PA3 (pin 7), 6 PC1 (pin 8), pull ups
        outputs     0 PA4 (EXP1 pin 1, beeper / BLTouch servo)
        PWM         0 hotend heater PD5 (OC1A), 1 bed heater PD4 (OC1B), both 10 Hz;
                    2 part fan PB4 (OC0B), 244 Hz
        ADC         0 hotend thermistor PA7 (ADC7), 1 bed thermistor PA6 (ADC6),
                    4.7k pull ups to 5 V
        link        USART1 on EXP1: RX PD2 (pin 5), TX PD3 (pin 3), GND pin 9, or
                    USART0 = the USB port (CH340)

    The JTAG port shares PC2 ... PC5 (X / Y / Z stop, X dir): main() turns
    it off.
************************************************************************/

#include <avr/io.h>

#define BOARD_NAME          "Creality v1.1.x (ATmega1284P)"

#define PIN_OUT(port, bit)  do { DDR##port |= _BV(bit); } while (0)
#define PIN_HIGH(port, bit) do { PORT##port |= _BV(bit); } while (0)
#define PIN_LOW(port, bit)  do { PORT##port &= (uint8_t)~_BV(bit); } while (0)

// steppers: one step generator each, direction high = positive
#define X_STEP_PORT     PORTD
#define X_STEP_BIT      7
#define X_DIR_PORT      PORTC
#define X_DIR_BIT       5
#define Y_STEP_PORT     PORTC
#define Y_STEP_BIT      6
#define Y_DIR_PORT      PORTC
#define Y_DIR_BIT       7
#define Z_STEP_PORT     PORTB
#define Z_STEP_BIT      3
#define Z_DIR_PORT      PORTB
#define Z_DIR_BIT       2
#define E_STEP_PORT     PORTB
#define E_STEP_BIT      1
#define E_DIR_PORT      PORTB
#define E_DIR_BIT       0

#define XYE_ENABLE_PORT PORTD               // active low
#define XYE_ENABLE_BIT  6
#define Z_ENABLE_PORT   PORTA
#define Z_ENABLE_BIT    5

// the board's own heater limits, a backup for LinuxCNC's control (Ender 3 stock: 100k NTC, beta
// 3950, 4.7k pull up, 10-bit ADC): lower ADC = hotter. Hotend ~280 C, bed ~126 C, sensor open /
// shorted: that heater off until the reading is back in range
#define HOTEND_ADC_HOT      45
#define BED_ADC_HOT         440
#define ADC_OPEN            1015
#define ADC_SHORT           5

#endif
