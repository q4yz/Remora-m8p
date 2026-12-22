#ifndef FAMILY_H
#define FAMILY_H

/***********************************************************************
    STM32F1

    What this MCU family implements of Remora's hardware interfaces
    (PORTING.md). Shared code asks for a feature with REMORA_HAS_...,
    never for a board or a family.
************************************************************************/

#include "stm32f1xx_hal.h"

#define FAMILY_NAME             "STM32F1"

// pin names are "PA_0" ... "PE_15": config.txt is checked against them
#define CONFIG_PIN_LAST_PORT    'E'

// milliseconds since boot, wraps
static inline uint32_t remoraMillis(void) { return HAL_GetTick(); }

#if defined(REMORA_SERIAL_NODE) && defined(TIM7)
// Serial IO node (node/nodeMain.cpp): its step tick on the basic timer TIM7 (no pins, mbed's us ticker is TIM4)
static inline uint32_t apb1TimerHz(void)
{
    return HAL_RCC_GetPCLK1Freq() * ((RCC->CFGR & RCC_CFGR_PPRE1_2) ? 2u : 1u);
}
#define TICK_TIM                TIM7
#define TICK_TIMER_NAME         "TIM7"
#define TICK_IRQ                TIM7_IRQn
#define TICK_CLK_ENABLE()       __HAL_RCC_TIM7_CLK_ENABLE()
#define TICK_TIMER_HZ()         apb1TimerHz()
#define REMORA_HAS_TICK_TIMER       // tickTimer.h: the serial node's step tick (TIM7)
#define REMORA_HAS_NODE_IO          // canNodeIo.h: GPIO / ADC by pin byte
#define REMORA_HAS_NODE_UART        // nodeUart.h: the serial node's link by DMA (USART1)
#endif

#endif
