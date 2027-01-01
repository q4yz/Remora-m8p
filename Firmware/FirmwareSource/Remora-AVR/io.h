#ifndef IO_H
#define IO_H

#include <stdint.h>

/***********************************************************************
    The board's I/O (board.h): driver enables, PWM outputs (heaters, fan)
    with the board's own heater limits, thermistor ADCs, digital inputs
    and outputs. Everything off / disabled after ioInit().
************************************************************************/

#define IO_PWM_HOTEND   0
#define IO_PWM_BED      1
#define IO_PWM_FAN      2
#define IO_ADC_HOTEND   0
#define IO_ADC_BED      1

void ioInit(void);
void ioEnable(uint8_t joints);              // joint enable bits: X / Y / E share one enable pin
void ioPwm(uint8_t channel, uint16_t duty); // 0 ... RU_DUTY_FULL, heaters limited by ioService()
void ioOutputs(uint16_t bits);
uint16_t ioInputs(void);
void ioOff(void);                           // drivers disabled, PWM and outputs off

void ioService(void);                       // main loop: ADC, heater limits
uint16_t ioAdc(uint8_t channel);            // averaged, 0 ... 65535
uint16_t ioAdcRaw(uint8_t channel);         // the same, 10 bit
uint8_t ioHeaterCut(void);                  // bit per heater: cut by the board's limits

#endif
