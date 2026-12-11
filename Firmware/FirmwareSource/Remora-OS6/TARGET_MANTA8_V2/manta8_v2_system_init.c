/*
 * SystemInit for the BTT Manta M8P V2.0 (STM32H723ZET6) behind the BTT SD card bootloader.
 *
 * Measured on the board: the bootloader jumps to the application with interrupts enabled
 * (PRIMASK 0) and SysTick still running with its interrupt (CSR 0x00010007, reload 0x8646F),
 * PLL1..3 on and PLL1 as the system clock. No NVIC line is enabled or pending.
 *
 * Under mbed, SysTick_Handler is the RTOS kernel tick. When the bootloader's SysTick fires
 * during mbed's start-up, before the kernel exists, the firmware faults. With mbed's own
 * SystemInit that happened in SetSysClock, a few ms after the jump; mbed's fault handler
 * reboots once, faults again and halts. No main(), no SPI link: MISO stays high (0xFF).
 *
 * This replaces mbed's weak SystemInit (TARGET_STM32H7/STM32Cube_FW/system_stm32h7xx_singlecore.c),
 * as TARGET_MANTA8/manta8_system_init.c does for the V1: SysTick and every NVIC line off, nothing
 * pending, clocks back to the reset state (HSI 64 MHz, PLLs off, waiting for each step), then
 * the rest of mbed's SystemInit (FPU, RCC reset values, FMC bank 1, VTOR).
 * TARGET_MANTA8_V2/system_clock.c then brings up 25 MHz HSE -> PLL1 -> 400 MHz.
 *
 * mbed's startup calls this after .data / .bss are initialised.
 */

#include "stm32h7xx.h"
#include "nvic_addr.h"
#include "crumb.h"

void SystemInit(void)
{
    // nothing may fire before mbed has set up its own handlers
    SysTick->CTRL = 0;
    for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); i++) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
    __DSB();
    __ISB();

#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
    SCB->CPACR |= ((3UL << (10 * 2)) | (3UL << (11 * 2)));     // CP10 / CP11 full access
#endif

    // flash wait states to the maximum first: safe at any clock
    MODIFY_REG(FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_7WS);

    // system clock back to HSI (divider 1, 64 MHz), then every PLL off
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CR &= ~RCC_CR_HSIDIV;
    while (!(RCC->CR & RCC_CR_HSIDIVF)) {}
    RCC->CFGR = 0x00000000;                                     // SW = HSI, MCOs off
    while (RCC->CFGR & RCC_CFGR_SWS) {}
    RCC->CR &= ~(RCC_CR_PLL1ON | RCC_CR_PLL2ON | RCC_CR_PLL3ON);
    while (RCC->CR & (RCC_CR_PLL1RDY | RCC_CR_PLL2RDY | RCC_CR_PLL3RDY)) {}

    // the rest as mbed's SystemInit: reset values
    RCC->CR &= 0xEAF6ED7FU;                 // HSEON, HSECSSON, CSION, RC48ON, CSIKERON, PLLs off
    RCC->D1CFGR = 0x00000000;
    RCC->D2CFGR = 0x00000000;
    RCC->D3CFGR = 0x00000000;
    RCC->PLLCKSELR = 0x02020200;
    RCC->PLLCFGR = 0x01FF0000;
    RCC->PLL1DIVR = 0x01010280;
    RCC->PLL1FRACR = 0x00000000;
    RCC->PLL2DIVR = 0x01010280;
    RCC->PLL2FRACR = 0x00000000;
    RCC->PLL3DIVR = 0x01010280;
    RCC->PLL3FRACR = 0x00000000;
    RCC->CR &= 0xFFFBFFFFU;                 // HSEBYP off
    RCC->CIER = 0x00000000;

    // FMC bank 1 off (ST errata: speculative reads to the FMC address range)
    FMC_Bank1_R->BTCR[0] = 0x000030D2;

    SCB->VTOR = NVIC_FLASH_VECTOR_ADDRESS;  // the application's vector table, as mbed's SystemInit

    crumb("SystemInit: bootloader SysTick / NVIC off, clocks on HSI 64 MHz");

    // the bootloader may jump with interrupts masked; mbed expects them enabled
    __enable_irq();
}
