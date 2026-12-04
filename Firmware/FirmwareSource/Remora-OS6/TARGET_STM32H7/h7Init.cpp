#include "mbed.h"
#include "stm32h7xx_hal.h"

#include <errno.h>
#include <sys/types.h>

/***********************************************************************
    STM32H7 memory set up for DMA (family.h)

    DMA1 / DMA2 (SPI link, LED chains) see neither the Cortex-M7's data
    cache nor the DTCM:

    - the data cache is switched off before main() (mbed_main runs after
      the global constructors, before main; SCB_DisableDCache writes back
      what the constructors left in the cache). At 550 MHz the firmware
      has time to spare, a cache with clean / invalidate around every
      transfer is not worth the risk of one forgotten line;
    - the heap is the AXI SRAM part only: mbed's split heap (MBED_SPLIT_HEAP)
      hands out the DTCM first, and a module made with new (its DMA buffer
      inside) would get memory the DMA cannot reach.
************************************************************************/

extern "C" void mbed_main(void)
{
    SCB_DisableDCache();
}


#if defined(MBED_SPLIT_HEAP)  // H723 (mbed's H743 linker script has one heap, in AXI SRAM)
// the AXI SRAM heap of the linker script (stm32h723xg.ld: .heap, between .bss and the end of SRAM)
extern uint32_t __mbed_sbrk_start;
extern uint32_t __mbed_krbs_start;

extern "C" caddr_t _sbrk(int incr)
{
    static uint32_t heap = (uint32_t)&__mbed_sbrk_start;
    uint32_t prev = heap;
    uint32_t next = heap + incr;

    if (next > (uint32_t)&__mbed_krbs_start)
    {
        errno = ENOMEM;
        return (caddr_t)-1;
    }
    heap = next;
    return (caddr_t)prev;
}
#endif
