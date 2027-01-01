#include "io.h"
#include "board.h"
#include "remoraUart.h"

#include <avr/io.h>

#define HEATER_TOP      1561                // Timer1 TOP: 16 MHz / 1024 / 1562 = 10 Hz
#define ADC_SAMPLES     16                  // per channel and average

static uint16_t duty[RU_PWMS];              // commanded
static uint8_t cut = 0x03;                  // heaters cut by the limits: both until the first reading
static uint16_t adcAvg[RU_ADCS];            // 10 bit
static uint16_t adcSum;
static uint8_t adcCount;
static uint8_t adcChannel;                  // 0 hotend (ADC7), 1 bed (ADC6)
static uint8_t adcValid;                    // channels with an average
static uint8_t adcDiscard;


void ioInit(void)
{
    // steppers: step / dir low, drivers disabled (enable high)
    DDRD |= _BV(7) | _BV(6);
    DDRC |= _BV(5) | _BV(6) | _BV(7);
    DDRB |= _BV(3) | _BV(2) | _BV(1) | _BV(0);
    DDRA |= _BV(5);
    PORTD |= _BV(XYE_ENABLE_BIT);
    PORTA |= _BV(Z_ENABLE_BIT);

    // endstops PC2 ... PC4 and the EXP1 inputs PC0, PC1, PA1, PA3 with pull ups
    PORTC |= _BV(2) | _BV(3) | _BV(4) | _BV(0) | _BV(1);
    PORTA |= _BV(1) | _BV(3);

    // output 0 PA4 low; PA0 the SD card chip select high, the card stays off the SPI pins
    DDRA |= _BV(4) | _BV(0);
    PORTA |= _BV(0);

    // heaters PD5 / PD4 low, Timer1 fast PWM with ICR1 as TOP, 1024 prescaler: 10 Hz
    DDRD |= _BV(5) | _BV(4);
    PORTD &= (uint8_t)~(_BV(5) | _BV(4));
    ICR1 = HEATER_TOP;
    TCCR1A = _BV(WGM11);
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS12) | _BV(CS10);

    // fan PB4 low, Timer0 fast PWM, 256 prescaler: 244 Hz
    DDRB |= _BV(4);
    PORTB &= (uint8_t)~_BV(4);
    TCCR0A = _BV(WGM01) | _BV(WGM00);
    TCCR0B = _BV(CS02);

    // ADC: AVCC reference, 16 MHz / 128 = 125 kHz, digital input buffers off on PA6 / PA7
    DIDR0 = _BV(ADC6D) | _BV(ADC7D);
    ADMUX = _BV(REFS0) | 7;
    ADCSRA = _BV(ADEN) | _BV(ADSC) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
}


void ioEnable(uint8_t joints)
{
    // X (0), Y (1), E (3) share PD6, Z (2) has PA5; active low
    if (joints & 0x0B) PORTD &= (uint8_t)~_BV(XYE_ENABLE_BIT); else PORTD |= _BV(XYE_ENABLE_BIT);
    if (joints & 0x04) PORTA &= (uint8_t)~_BV(Z_ENABLE_BIT); else PORTA |= _BV(Z_ENABLE_BIT);
}


// a PWM output: off and full on with the pin itself, no spike of one timer count
static void writePwm(uint8_t channel)
{
    uint16_t d = duty[channel];
    if ((channel == IO_PWM_HOTEND || channel == IO_PWM_BED) && (cut & (1u << channel))) d = 0;
    if (d > RU_DUTY_FULL) d = RU_DUTY_FULL;

    if (channel == IO_PWM_FAN)
    {
        if (d == 0) { TCCR0A &= (uint8_t)~_BV(COM0B1); PORTB &= (uint8_t)~_BV(4); }
        else if (d == RU_DUTY_FULL) { TCCR0A &= (uint8_t)~_BV(COM0B1); PORTB |= _BV(4); }
        else { OCR0B = (uint8_t)(((uint32_t)d * 255u) / RU_DUTY_FULL); TCCR0A |= _BV(COM0B1); }
        return;
    }

    uint8_t com = channel == IO_PWM_HOTEND ? _BV(COM1A1) : _BV(COM1B1);
    uint8_t pin = channel == IO_PWM_HOTEND ? _BV(5) : _BV(4);
    if (d == 0) { TCCR1A &= (uint8_t)~com; PORTD &= (uint8_t)~pin; }
    else if (d == RU_DUTY_FULL) { TCCR1A &= (uint8_t)~com; PORTD |= pin; }
    else
    {
        uint16_t ocr = (uint16_t)(((uint32_t)d * (HEATER_TOP + 1)) / RU_DUTY_FULL);
        if (channel == IO_PWM_HOTEND) OCR1A = ocr; else OCR1B = ocr;
        TCCR1A |= com;
    }
}


void ioPwm(uint8_t channel, uint16_t d)
{
    if (channel >= RU_PWMS) return;
    if (d == duty[channel]) return;
    duty[channel] = d;
    writePwm(channel);
}


void ioOutputs(uint16_t bits)
{
    if (bits & 1) PORTA |= _BV(4); else PORTA &= (uint8_t)~_BV(4);
}


uint16_t ioInputs(void)
{
    uint8_t c = PINC, a = PINA;
    uint16_t in = 0;
    if (c & _BV(2)) in |= 1u << 0;          // X stop
    if (c & _BV(3)) in |= 1u << 1;          // Y stop
    if (c & _BV(4)) in |= 1u << 2;          // Z stop
    if (c & _BV(0)) in |= 1u << 3;          // EXP1 pin 2
    if (a & _BV(1)) in |= 1u << 4;          // EXP1 pin 6
    if (a & _BV(3)) in |= 1u << 5;          // EXP1 pin 7
    if (c & _BV(1)) in |= 1u << 6;          // EXP1 pin 8
    return in;
}


void ioOff(void)
{
    ioEnable(0);
    for (uint8_t i = 0; i < RU_PWMS; i++) ioPwm(i, 0);
    ioOutputs(0);
}


// the board's limits: too hot, sensor open or shorted -> that heater off until the reading is fine
static void checkHeater(uint8_t channel, uint16_t adc, uint16_t hot)
{
    uint8_t bit = (uint8_t)(1u << channel);
    uint8_t bad = adc < hot || adc > ADC_OPEN || adc < ADC_SHORT;
    if (bad == ((cut & bit) != 0)) return;
    if (bad) cut |= bit; else cut &= (uint8_t)~bit;
    writePwm(channel);
}


void ioService(void)
{
    if (ADCSRA & _BV(ADSC)) return;         // converting, 104 us

    if (adcDiscard) adcDiscard = 0;         // the first conversion after a channel change
    else
    {
        adcSum += ADC;
        if (++adcCount >= ADC_SAMPLES)
        {
            adcAvg[adcChannel] = (uint16_t)(adcSum / ADC_SAMPLES);
            adcValid |= (uint8_t)(1u << adcChannel);
            adcSum = 0;
            adcCount = 0;
            if (adcChannel == IO_ADC_HOTEND) checkHeater(IO_PWM_HOTEND, adcAvg[adcChannel], HOTEND_ADC_HOT);
            else checkHeater(IO_PWM_BED, adcAvg[adcChannel], BED_ADC_HOT);
            adcChannel ^= 1;
            ADMUX = (uint8_t)(_BV(REFS0) | (adcChannel == IO_ADC_HOTEND ? 7 : 6));
            adcDiscard = 1;
        }
    }
    ADCSRA |= _BV(ADSC);
}


uint16_t ioAdcRaw(uint8_t channel)
{
    return channel < RU_ADCS ? adcAvg[channel] : 0;
}


uint16_t ioAdc(uint8_t channel)
{
    if (channel >= RU_ADCS || !(adcValid & (1u << channel))) return 0;
    return (uint16_t)(adcAvg[channel] << 6);        // 10 bit -> 0 ... 65472
}


uint8_t ioHeaterCut(void)
{
    return cut;
}
