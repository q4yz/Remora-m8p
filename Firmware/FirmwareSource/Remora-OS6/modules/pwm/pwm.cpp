#include "pwm.h"
#include "hardwarePwm.h"

#define PID_PWM_MAX 256		// 8 bit resolution

/***********************************************************************
                MODULE CONFIGURATION AND CREATION FROM JSON     
************************************************************************/

void createPWM()
{
    const char* comment = module["Comment"] | "";
    printf("%s\n", comment);

    int sp = module["SP[i]"] | -1;
    int pwmMax = module["PWM Max"];
    const char* pin = module["PWM Pin"] | "";

    const char* hardware = module["Hardware PWM"] | "False";    // optional: LinuxCNC_UI never sends it
    const char* variable = module["Variable Freq"] | "False";
    int period_sp = module["Period SP[i]"] | -1;
    int period = module["Period us"];
    float safeDuty = module["Safe Duty"] | 0.0f;      // duty (%) while LinuxCNC is disconnected
    int tempPv = module["Temp PV[i]"] | -1;           // optional paired thermistor PV[i] for hard thermal cutoff
    float minTemp = module["Min Temp"] | 5.0f;
    float maxTemp = module["Max Temp"] | 0.0f;
    volatile float* ptrTempPV = (tempPv >= 0 && tempPv < VARIABLES && maxTemp > 0.0f)
        ? &txData.processVariable[tempPv] : nullptr;

    if (sp < 0 || sp >= VARIABLES)
    {
        printf("Error - PWM SP[i] %d out of range\n", sp);
        return;
    }

    printf("Safe duty %d%%\n", (int)safeDuty);
    if (ptrTempPV)
    {
        printf("Thermal cutoff on PV[%d]: %.1f .. %.1f C\n", tempPv, minTemp, maxTemp);
    }

    printf("Make PWM at pin %s\n", pin);
    
    ptrSetPoint[sp] = &rxData.setPoint[sp];

    if (!strcmp(hardware,"True"))
    {
        // Hardware PWM
        if (!strcmp(variable,"True"))
        {
            if (period_sp < 0 || period_sp >= VARIABLES)
            {
                printf("Error - PWM Period SP[i] %d out of range\n", period_sp);
                return;
            }
            // Variable frequency hardware PWM
            ptrSetPoint[period_sp] = &rxData.setPoint[period_sp];

            HardwarePWM* pwm = new HardwarePWM(*ptrSetPoint[period_sp], *ptrSetPoint[sp], period, pin);
            pwm->setSafeDuty(safeDuty);
            pwm->setTempLimit(ptrTempPV, minTemp, maxTemp);
            servoThread->registerModule(pwm);
        }
        else
        {
            // Fixed frequency hardware PWM
            HardwarePWM* pwm = new HardwarePWM(*ptrSetPoint[sp], period, pin);
            pwm->setSafeDuty(safeDuty);
            pwm->setTempLimit(ptrTempPV, minTemp, maxTemp);
            servoThread->registerModule(pwm);
        }
    }
    else
    {
        // Software PWM
        if (pwmMax != 0) // use configuration file value for pwmMax - useful for 12V on 24V systems
        {
            PWM* pwm = new PWM(*ptrSetPoint[sp], pin, pwmMax);
            pwm->setSafeDuty(safeDuty);
            pwm->setTempLimit(ptrTempPV, minTemp, maxTemp);
            servoThread->registerModule(pwm);
        }
        else // use default value of pwmMax
        {
            PWM* pwm = new PWM(*ptrSetPoint[sp], pin);
            pwm->setSafeDuty(safeDuty);
            pwm->setTempLimit(ptrTempPV, minTemp, maxTemp);
            servoThread->registerModule(pwm);
        }
    }
}


/***********************************************************************
                METHOD DEFINITIONS
************************************************************************/

PWM::PWM(volatile float &ptrSP, std::string portAndPin) :
	ptrSP(&ptrSP),
	portAndPin(portAndPin)
{
	printf("Creating software PWM @ pin %s\n", this->portAndPin.c_str());
    //cout << "Creating software PWM @ pin " << this->portAndPin << endl;

	this->pwm = new SoftPWM(this->portAndPin);
	this->pwmMax = PID_PWM_MAX-1;
	this->pwm->setMaxPwm(this->pwmMax);
	this->safeDuty = 0;
	this->ptrTempPV = nullptr;
	this->minTemp = 0.0f;
	this->maxTemp = 0.0f;
}

// use the following constructor when using 12v devices on a 24v system
PWM::PWM(volatile float &ptrSP, std::string portAndPin, int pwmMax) :
	ptrSP(&ptrSP),
	portAndPin(portAndPin),
	pwmMax(pwmMax < 0 ? 0 : (pwmMax > PID_PWM_MAX - 1 ? PID_PWM_MAX - 1 : pwmMax))
{
	printf("Creating software PWM with PWM Max @ pin %s\n", this->portAndPin.c_str());
    //cout << "Creating software PWM with PWM Max @ pin " << this->portAndPin << endl;

	this->pwm = new SoftPWM(this->portAndPin);
	this->pwm->setMaxPwm(this->pwmMax);
	this->safeDuty = 0;
	this->ptrTempPV = nullptr;
	this->minTemp = 0.0f;
	this->maxTemp = 0.0f;
}


void PWM::setSafeDuty(float duty)
{
	this->safeDuty = duty;
}


void PWM::setTempLimit(volatile float *ptrPV, float minT, float maxT)
{
	this->ptrTempPV = ptrPV;
	this->minTemp = minT;
	this->maxTemp = maxT;
}



void PWM::update()
{
	float SP;

	// update the speed SP, or use the safe duty while LinuxCNC is disconnected
	// (off once the safe timeout is over: a fan must not run for ever without LinuxCNC)
	this->SP = mcuShutdown ? 0.0f : (!commsLost ? *(this->ptrSP) : (safeExpired ? 0.0f : this->safeDuty));

	// Hard on-MCU thermistor range cutoff: if the paired sensor is out of [minTemp, maxTemp]
	// (or NaN), cut heater power to 0% regardless of what SPI commands.
	if (this->ptrTempPV != nullptr && this->maxTemp > 0.0f)
	{
		float temp = *(this->ptrTempPV);
		if (!(temp >= this->minTemp && temp <= this->maxTemp))
		{
			this->SP = 0.0f;
		}
	}

    // ensure SP is within range (negated check also turns NaN into 0)
	if (!(this->SP >= 0.0f)) this->SP = 0.0f;
	if (this->SP > 100.0f) this->SP = 100.0f;

	// the SP is as a percentage (%)
	// scale the pwm output range (0 - pwmMax) = (0 - 100%)

	SP = this->pwmMax * (this->SP / 100.0);

	this->pwm->setPwmSP(int(SP));

	this->pwm->update();
}

void PWM::slowUpdate()
{
	return;
}
