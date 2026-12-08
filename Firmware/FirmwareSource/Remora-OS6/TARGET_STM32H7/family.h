#ifndef FAMILY_H
#define FAMILY_H

/***********************************************************************
    STM32H7 (Cortex-M7F): BTT Manta M8P V2.0 (STM32H723, 400 MHz), SKR 3 (STM32H743)

    What this MCU family implements of Remora's hardware interfaces
    (PORTING.md). Shared code asks for a feature with REMORA_HAS_...,
    never for a board or a family.

    Memory: the data cache is switched off at boot (h7Init.cpp) - the
    SPI link, the LED chains and the SD card move data by DMA, which
    does not see the cache. A DMA buffer must not be on the stack or the
    heap's first part either: both are in the DTCM (0x20000000), which
    DMA1 / DMA2 cannot reach. Static buffers (.bss, AXI SRAM) are right.
************************************************************************/

#include "stm32h7xx_hal.h"

#define FAMILY_NAME             "STM32H7"

// pin names are "PA_0" ... "PH_15": config.txt is checked against them
#define CONFIG_PIN_LAST_PORT    'H'

// milliseconds since boot, wraps
static inline uint32_t remoraMillis(void) { return HAL_GetTick(); }

// the clock of the APB1 / APB2 timers: PCLK, doubled when the APB is divided (M8P V2.0 at 400 MHz:
// 100 MHz APB, 200 MHz timers)
static inline uint32_t apb1TimerHz(void)
{
    return HAL_RCC_GetPCLK1Freq() * ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1_2) ? 2u : 1u);
}
static inline uint32_t apb2TimerHz(void)
{
    return HAL_RCC_GetPCLK2Freq() * ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE2_2) ? 2u : 1u);
}

// the timers of the shared STM32 drivers (TARGET_STM/drivers). The threads use TIM6 / TIM7 (TIM15
// for the unused comms thread), mbed's us ticker TIM5. The step timer is TIM24 (H72x / H73x only,
// 32 bit, used as 16 bit): its channels are on no pin a module uses; prescaled by 4 (50 MHz at a 200 MHz
// timer clock) so a 16 bit period is 1.3 ms. Tick timer TIM12 (channels on PB14 / PB15, the SD card's SPI2)
#if defined(TIM24)
#define STEP_TIMER              TIM24
#define STEP_TIMER_NAME         "TIM24"
#define STEP_TIMER_IRQ          TIM24_IRQn
#define STEP_TIMER_CLK_ENABLE() __HAL_RCC_TIM24_CLK_ENABLE()
#define STEP_TIMER_PSC          3
#define STEP_TIMER_HZ()         (apb1TimerHz() / (STEP_TIMER_PSC + 1))
#define REMORA_HAS_STEP_TIMER       // stepTimer.h: interrupt step generation (TIM24)
#endif
// the threads' timers count at the timer clock / 5 (thread/timer.h TIM_PSC): run times are in these ticks
#define THREAD_TICKS_PER_US()   (apb1TimerHz() / 5 / 1000000)

#define TICK_TIM                TIM12
#define TICK_TIMER_NAME         "TIM12"
#define TICK_IRQ                TIM8_BRK_TIM12_IRQn
#define TICK_CLK_ENABLE()       __HAL_RCC_TIM12_CLK_ENABLE()
#define TICK_TIMER_HZ()         apb1TimerHz()

// the optional interfaces this family implements, in TARGET_STM32H7/drivers/ or the shared TARGET_STM/drivers/
#define REMORA_HAS_TICK_TIMER       // tickTimer.h: the tick of the bit-banged TMC2209 UART (TIM12)
#define REMORA_HAS_NODE_IO          // canNodeIo.h: GPIO / ADC by pin byte (the TMC2209 UART)
#define REMORA_HAS_CAN              // CanBus.h: canBusCreate (FDCAN, polled)
#define REMORA_HAS_LED_CHAIN        // ledChain.h: WS2812 chains (timer + DMA stream)
#define REMORA_HAS_MCU_TEMP         // mcuTempSensor.h: the internal temperature sensor (ADC3)
#define REMORA_HAS_THREAD_STATS     // pruThread: run times and overruns, kept over a reset (debug builds)
#define REMORA_HAS_BOOT_INFO        // bootInfo.h: reset cause and the thread statistics before it (debug builds)

#endif
