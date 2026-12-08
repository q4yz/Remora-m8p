#include "interrupt.h"
#include "stm32h7xx_hal.h"

#include <cstdio>

// Define the vector table, it is only declared in the class declaration
Interrupt* Interrupt::ISRVectorTable[] = {0};

// Constructor
Interrupt::Interrupt(void){}


// Methods

void Interrupt::Register(int interruptNumber, Interrupt* intThisPtr)
{
	printf("Registering interrupt for interrupt number = %d\n", interruptNumber);
	ISRVectorTable[interruptNumber] = intThisPtr;
}

void Interrupt::TIM6_Wrapper(void)
{
	ISRVectorTable[TIM6_DAC_IRQn]->ISR_Handler();
}

void Interrupt::TIM7_Wrapper(void)
{
	ISRVectorTable[TIM7_IRQn]->ISR_Handler();
}

void Interrupt::TIM15_Wrapper(void)
{
	ISRVectorTable[TIM15_IRQn]->ISR_Handler();
}
