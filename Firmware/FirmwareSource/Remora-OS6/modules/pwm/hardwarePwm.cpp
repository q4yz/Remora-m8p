#include "hardwarePwm.h"
#include "extern.h"

using namespace std;

#define PWMPERIOD 200

HardwarePWM::HardwarePWM(volatile float &ptrPwmPulseWidth, int pwmPeriod, std::string pin) :
    ptrPwmPulseWidth(&ptrPwmPulseWidth),
    pwmPeriod(pwmPeriod),
    pwmPulseWidth(0.0f),
	pin(pin)
{
    printf("Creating Hardware PWM at pin %s\n", this->pin.c_str());

    variablePeriod = false;
    safeDuty = 0;
    ptrTempPV = nullptr;
    minTemp = 0.0f;
    maxTemp = 0.0f;

    if (this->pwmPeriod <= 0)
    {
        this->pwmPeriod = PWMPERIOD;
    }

    Pin* dummyPin = new Pin(pin, 1);
    this->pwmPin = dummyPin->hardware_pwm();
    delete dummyPin;

    if (this->pwmPin == NULL) {
        printf("  Error: Hardware PWM cannot use this pin (Refer to Hardware Documents for Pin Information)\n");
        return;
    }

    this->pwmPin->period_us(this->pwmPeriod);
    this->pwmPin->pulsewidth_us(0);
}


HardwarePWM::HardwarePWM(volatile float &ptrPwmPeriod, volatile float &ptrPwmPulseWidth, int pwmPeriod, std::string pin) :
    ptrPwmPeriod(&ptrPwmPeriod),
    ptrPwmPulseWidth(&ptrPwmPulseWidth),
    pwmPeriod(pwmPeriod),
    pwmPulseWidth(0.0f),
	pin(pin)
{
    printf("Creating variable frequency Hardware PWM at pin %s\n", this->pin.c_str());

    variablePeriod = true;
    safeDuty = 0;
    ptrTempPV = nullptr;
    minTemp = 0.0f;
    maxTemp = 0.0f;

    if (this->pwmPeriod <= 0)
    {
        this->pwmPeriod = PWMPERIOD;
    }

    Pin* dummyPin = new Pin(pin, 1);
    this->pwmPin = dummyPin->hardware_pwm();
    delete dummyPin;

    if (this->pwmPin == NULL) {
        printf("  Error: Hardware PWM cannot use this pin (Refer to Hardware Documents for Pin Information)\n");
        return;
    }

    this->pwmPin->period_us(this->pwmPeriod);
    this->pwmPin->pulsewidth_us(0);
}


void HardwarePWM::update()
{
    if (this->pwmPin == NULL) return;

    if (variablePeriod)
    {
        float p = *(this->ptrPwmPeriod);
        int newPeriod = (p >= 1.0f) ? (int)p : 0;
        if (newPeriod > 0 && newPeriod != this->pwmPeriod)
        {
            // PWM period has changed
            this->pwmPeriod = newPeriod;
            this->pwmPin->period_us(this->pwmPeriod);
            this->pwmPulseWidth_us = (this->pwmPeriod * this->pwmPulseWidth) / 100.0;
            this->pwmPin->pulsewidth_us(this->pwmPulseWidth_us);
        }
    }

    // use the safe duty while LinuxCNC is disconnected
    // (off once the safe timeout is over: a fan must not run for ever without LinuxCNC)
    float pulseWidth = mcuShutdown ? 0.0f : (!commsLost ? *(this->ptrPwmPulseWidth) : (safeExpired ? 0.0f : this->safeDuty));

    // Hard on-MCU thermistor range cutoff: if the paired sensor is out of [minTemp, maxTemp]
    // (or NaN), cut heater power to 0% regardless of what SPI commands.
    if (this->ptrTempPV != nullptr && this->maxTemp > 0.0f)
    {
        float temp = *(this->ptrTempPV);
        if (!(temp >= this->minTemp && temp <= this->maxTemp))
        {
            pulseWidth = 0.0f;
        }
    }

    // clamp to [0, 100]% (negated check also turns NaN into 0)
    if (!(pulseWidth >= 0.0f)) pulseWidth = 0.0f;
    if (pulseWidth > 100.0f) pulseWidth = 100.0f;

    if (pulseWidth != this->pwmPulseWidth)
    {
        // PWM duty has changed
        this->pwmPulseWidth = pulseWidth;
        this->pwmPulseWidth_us = (this->pwmPeriod * this->pwmPulseWidth) / 100.0;
        this->pwmPin->pulsewidth_us(this->pwmPulseWidth_us);
    } 

    return;
}


void HardwarePWM::setSafeDuty(float duty)
{
    this->safeDuty = duty;
}


void HardwarePWM::setTempLimit(volatile float *ptrPV, float minT, float maxT)
{
    this->ptrTempPV = ptrPV;
    this->minTemp = minT;
    this->maxTemp = maxT;
}


void HardwarePWM::slowUpdate()
{
	return;
}
