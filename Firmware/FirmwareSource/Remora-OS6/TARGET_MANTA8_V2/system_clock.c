/*
 * System clock of the BTT Manta M8P V2.0 (STM32H723ZET6, 25 MHz crystal on PH0 / PH1)
 *
 * mbed's STM32H723xG system_clock.c is written for the Nucleo's 8 MHz HSE; its SetSysClock_PLL_HSE
 * is weak, this one replaces it:
 *
 *   25 MHz HSE / 5 = 5 MHz -> x160 = 800 MHz VCO -> /2 = 400 MHz SYSCLK
 *   AHB 200 MHz, APB1..4 100 MHz, the APB timers 200 MHz
 *
 * 400 MHz, as Klipper runs this MCU: 550 MHz needs the CPU_FREQ_BOOST option bit, which the BTT
 * bootloader does not set. Voltage scale 1 is enough for 400 MHz.
 *
 * The bootloader starts the application with its own clocks running. mbed's SystemInit puts the RCC
 * back to its reset state (HSI, PLLs off) before this runs; the PLL is switched off here once more
 * in case it was still the system clock.
 */

#include "stm32h7xx.h"
#include "mbed_toolchain.h"
#include "crumb.h"

uint8_t SetSysClock_PLL_HSE(uint8_t bypass)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    crumb(bypass ? "SetSysClock_PLL_HSE(bypass)" : "SetSysClock_PLL_HSE(crystal)");
    // the system clock on HSI, PLL1 off: HAL_RCC_OscConfig refuses to change a running system PLL
    if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
        RCC->CR |= RCC_CR_HSION;
        while (!(RCC->CR & RCC_CR_HSIRDY)) {}
        RCC->CFGR &= ~RCC_CFGR_SW;
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {}
    }
    RCC->CR &= ~RCC_CR_PLL1ON;
    while (RCC->CR & RCC_CR_PLL1RDY) {}

    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}
    crumb("clock: supply LDO, VOS1 ready");

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = bypass ? RCC_HSE_BYPASS : RCC_HSE_ON;
    osc.HSI48State = RCC_HSI48_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 5;       // 5 MHz
    osc.PLL.PLLN = 160;     // 800 MHz VCO
    osc.PLL.PLLP = 2;       // 400 MHz
    osc.PLL.PLLQ = 8;       // 100 MHz (SPI / FDCAN kernel clock, if selected)
    osc.PLL.PLLR = 2;       // 400 MHz
    osc.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;    // 4 - 8 MHz
    osc.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    osc.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        crumb("clock: HAL_RCC_OscConfig FAILED");
        return 0;
    }
    crumb("clock: HSE + PLL1 on");

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                  | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.SYSCLKDivider = RCC_SYSCLK_DIV1;
    clk.AHBCLKDivider = RCC_HCLK_DIV2;
    clk.APB3CLKDivider = RCC_APB3_DIV2;
    clk.APB1CLKDivider = RCC_APB1_DIV2;
    clk.APB2CLKDivider = RCC_APB2_DIV2;
    clk.APB4CLKDivider = RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) {
        crumb("clock: HAL_RCC_ClockConfig FAILED");
        return 0;
    }
    crumb("clock: 400 MHz OK");
    return 1;
}
