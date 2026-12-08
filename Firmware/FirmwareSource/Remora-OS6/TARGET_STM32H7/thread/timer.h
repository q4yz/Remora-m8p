#ifndef TIMER_H
#define TIMER_H

#include "mbed.h"
#include <stdint.h>

#include "family.h"

// The timers count at 200 MHz (M8P V2.0: APB1 / APB2 100 MHz, doubled; SKR 3: 240 MHz): prescaled by 5
// to 40 MHz, the 16 bit TIM6 / TIM7 reach down to 610 Hz (the 1 kHz servo thread)
#define TIM_PSC 5
#define APB1CLK apb1TimerHz()
#define APB2CLK apb2TimerHz()

class TimerInterrupt; // forward declatation
class pruThread; // forward declatation

class pruTimer
{
	friend class TimerInterrupt;

	private:

		TimerInterrupt* 	interruptPtr;
		TIM_TypeDef* 	    timer;
		IRQn_Type 			irq;
		uint32_t 			frequency;
		pruThread* 			timerOwnerPtr;

		void startTimer(void);
		void timerTick();			// Private timer tiggered method

	public:

		pruTimer(TIM_TypeDef* timer, IRQn_Type irq, uint32_t frequency, pruThread* ownerPtr);
        void stopTimer(void);

};

#endif
