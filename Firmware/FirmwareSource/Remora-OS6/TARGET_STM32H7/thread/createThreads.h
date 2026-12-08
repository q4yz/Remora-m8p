#include "extern.h"


void createThreads(void)
{
    // Create the thread objects and set the interrupt vectors to RAM. This is needed
    // as we are using the SD bootloader that requires a different code starting
    // address. Also set interrupt priority with NVIC_SetPriority.

    // TIM5 is the mbed us_ticker on the H7 (wait_us, HAL_GetTick) and must not be used here.
    // The basic timers TIM6 and TIM7 have no pins, so they don't clash with hardware PWM either.
    // Priorities (16 levels on the Cortex-M7): 0 the SPI NSS edge, the step and tick timers;
    // then the base thread, the servo thread, the comms thread.

    baseThread = new pruThread(TIM6, TIM6_DAC_IRQn, base_freq);
    NVIC_SetVector(TIM6_DAC_IRQn, (uint32_t)TIM6_IRQHandler);
    NVIC_SetPriority(TIM6_DAC_IRQn, 1);

    servoThread = new pruThread(TIM7, TIM7_IRQn, servo_freq);
    NVIC_SetVector(TIM7_IRQn, (uint32_t)TIM7_IRQHandler);
    NVIC_SetPriority(TIM7_IRQn, 2);

    // created, not started by main.cpp: TIM15's channels (PE5 / PE6) are step / dir pins here
    commsThread = new pruThread(TIM15, TIM15_IRQn, PRU_COMMSFREQ);
    NVIC_SetVector(TIM15_IRQn, (uint32_t)TIM15_IRQHandler);
    NVIC_SetPriority(TIM15_IRQn, 3);
}
