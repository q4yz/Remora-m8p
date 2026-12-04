#ifndef PWM_H
#define PWM_H

#include <cstdint>
//#include <iostream>
#include <string>

#include "modules/module.h"
#include "drivers/softPwm/softPwm.h"

#include "extern.h"

void createPWM(void);

class PWM : public Module
{

	private:

		volatile float* ptrSP; 			// pointer to the data source
		int 			SP;
		std::string 	portAndPin;
		int 			pwmMax;
		float 			safeDuty;		// duty (%) while LinuxCNC is disconnected
		volatile float* ptrTempPV;		// optional paired thermistor PV[i] for on-MCU thermal cutoff
		float 			minTemp;
		float 			maxTemp;

		SoftPWM* 		pwm;			// pointer to PWM object - output


	public:

		PWM(volatile float&, std::string);
		PWM(volatile float&, std::string, int);

		void setSafeDuty(float);
		void setTempLimit(volatile float*, float, float);

		virtual void update(void);
		virtual void slowUpdate(void);
};

#endif
