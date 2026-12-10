#ifndef REMORA_CRUMB_H
#define REMORA_CRUMB_H

/***********************************************************************
    Boot breadcrumbs for debug builds (REMORA_DEBUG) on STM32H7.

    crumb("text") prints "[text]" on USART1 TX PA9 with raw register
    access: no mbed stdio, no RTOS, no interrupts. So it works from the
    first line of SetSysClock up to main(), where a hang before the first
    printf would otherwise show nothing at all. 115200 baud on the
    current PCLK2 (HAL_RCC_GetPCLK2Freq). A USART1 that mbed's stdio has
    already set up to the same baud rate is used as it is.

    Release builds: crumb() compiles to nothing.
************************************************************************/

#if defined(REMORA_DEBUG) && REMORA_DEBUG && defined(TARGET_STM32H7)

#include "stm32h7xx_hal.h"

static inline void crumbPutc(char c)
{
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {}
    USART1->TDR = (uint8_t)c;
}

static inline void crumb(const char *s)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
#if defined(RCC_D2CCIP2R_USART16910SEL)
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16910SEL;       // kernel clock = PCLK2 (H723/H733/H725/H735)
#else
    RCC->D2CCIP2R &= ~RCC_D2CCIP2R_USART16SEL;          // kernel clock = PCLK2
#endif
    GPIOA->MODER = (GPIOA->MODER & ~(3u << 18)) | (2u << 18);       // PA9 alternate function
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFu << 4)) | (7u << 4);     // AF7 = USART1_TX

    uint32_t brr = (HAL_RCC_GetPCLK2Freq() + 57600u) / 115200u;
    if (!(USART1->CR1 & USART_CR1_UE) || USART1->BRR != brr) {
        while ((USART1->CR1 & USART_CR1_UE) && !(USART1->ISR & USART_ISR_TC)) {}
        USART1->CR1 = 0;
        USART1->BRR = brr;
        USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
    }
    crumbPutc('[');
    while (*s) crumbPutc(*s++);
    crumbPutc(']'); crumbPutc('\r'); crumbPutc('\n');
    while (!(USART1->ISR & USART_ISR_TC)) {}
}

#else
#define crumb(s) do {} while (0)
#endif

#endif
