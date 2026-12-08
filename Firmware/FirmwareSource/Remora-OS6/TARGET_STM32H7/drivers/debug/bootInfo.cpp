#include "bootInfo.h"

#include "mbed.h"
#include "stm32h7xx_hal.h"
#include "pruThread.h"
#include "family.h"

void familyDebugBootInfo(void)
{
    printf("[debug] reset cause:");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) printf(" power-on");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) && !__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) printf(" brown-out");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) printf(" reset-pin");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) printf(" software");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST)) printf(" WATCHDOG");
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG1RST)) printf(" WINDOW-WATCHDOG");
    printf("\n");
    __HAL_RCC_CLEAR_RESET_FLAGS();

    // what the threads did before this reset (RTC backup registers survive it, not a power cycle)
    uint32_t bMax, bOvr, sMax, sOvr;
    pruThread::bkpEnable();
    pruThread::bkpLoad(0, &bMax, &bOvr);
    pruThread::bkpLoad(1, &sMax, &sOvr);
    uint32_t tpu = THREAD_TICKS_PER_US();
    printf("[debug] before this reset: base thread max %lu us, %lu overruns; servo thread max %lu us, %lu overruns\n",
           (unsigned long)(bMax / tpu), (unsigned long)bOvr, (unsigned long)(sMax / tpu), (unsigned long)sOvr);
    pruThread::bkpClear();
}
