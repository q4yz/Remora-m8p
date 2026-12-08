#include "mcuTempSensor.h"

#include "mbed.h"
#include "stm32h7xx_hal.h"

/***********************************************************************
    STM32H7 internal temperature sensor (ADC3), the supply (VDDA)
    measured with VREFINT

    ADC3 is set up once with the HAL (12 bit on the H72x / H73x, whose
    ADC3 is a 12 bit ADC; 16 bit on the others); a reading is two
    conversions of ~17 us (247.5 cycles at 15 MHz, the temperature
    sensor needs at least 9 us).

    The factory calibration (TS_CAL1 at 30 degC, TS_CAL2 at 110 degC,
    VREFINT_CAL, all at VDDA 3.3 V) is 16 bit on most H7 parts, 12 bit
    on some: the values say which (a 12 bit one is below 4096).
************************************************************************/

extern "C" void analogin_pll_configuration(void);   // TARGET_STM32H7/analogin_device.c: the ADC clock

static ADC_HandleTypeDef adc;
static bool initialised = false;

#if defined(ADC_VER_V5_V90)
#define TEMP_RESOLUTION         ADC_RESOLUTION_12B
#define TEMP_BITS               12
#define TEMP_SAMPLETIME         ADC3_SAMPLETIME_247CYCLES_5
#else
#define TEMP_RESOLUTION         ADC_RESOLUTION_16B
#define TEMP_BITS               16
#define TEMP_SAMPLETIME         ADC_SAMPLETIME_387CYCLES_5
#endif


void mcuTempSensorInit(void)
{
    analogin_pll_configuration();
    __HAL_RCC_ADC3_CLK_ENABLE();

    adc.Instance = ADC3;
    adc.State = HAL_ADC_STATE_RESET;
    adc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
    adc.Init.Resolution = TEMP_RESOLUTION;
    adc.Init.ScanConvMode = ADC_SCAN_DISABLE;
    adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc.Init.LowPowerAutoWait = DISABLE;
    adc.Init.ContinuousConvMode = DISABLE;
    adc.Init.NbrOfConversion = 1;
    adc.Init.DiscontinuousConvMode = DISABLE;
    adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    adc.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
    adc.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&adc) != HAL_OK) return;
    HAL_ADCEx_Calibration_Start(&adc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

    // sensor and reference on (a channel set up switches its path on, the sensor start-up waited for here)
    LL_ADC_SetCommonPathInternalCh(ADC3_COMMON, LL_ADC_GetCommonPathInternalCh(ADC3_COMMON)
                                   | LL_ADC_PATH_INTERNAL_TEMPSENSOR | LL_ADC_PATH_INTERNAL_VREFINT);
    wait_us(100);
    initialised = true;
}


bool mcuTempSensorReady(void)
{
    if (!initialised) return false;
    // an AnalogIn on an ADC3 pin switches the internal paths off after its read
    const uint32_t paths = LL_ADC_PATH_INTERNAL_TEMPSENSOR | LL_ADC_PATH_INTERNAL_VREFINT;
    uint32_t now = LL_ADC_GetCommonPathInternalCh(ADC3_COMMON);
    if ((now & paths) == paths) return true;
    LL_ADC_SetCommonPathInternalCh(ADC3_COMMON, now | paths);
    return false;
}


// one conversion, 0 on failure
static uint32_t convert(uint32_t channel)
{
    if (LL_ADC_REG_IsConversionOngoing(ADC3)) return 0;

    ADC_ChannelConfTypeDef c = {0};
    c.Channel = channel;
    c.Rank = ADC_REGULAR_RANK_1;
    c.SamplingTime = TEMP_SAMPLETIME;
    c.SingleDiff = ADC_SINGLE_ENDED;
    c.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&adc, &c) != HAL_OK) return 0;
    if (HAL_ADC_Start(&adc) != HAL_OK) return 0;
    uint32_t v = 0;
    for (int i = 0; i < 100000; i++)
    {
        if (ADC3->ISR & ADC_ISR_EOC)
        {
            v = ADC3->DR;
            break;
        }
    }
    HAL_ADC_Stop(&adc);
    return v;
}


bool mcuTempSensorRead(float* degC)
{
    if (!initialised) return false;
    uint32_t vrefRaw = convert(ADC_CHANNEL_VREFINT);
    uint32_t tempRaw = convert(ADC_CHANNEL_TEMPSENSOR);
    if (vrefRaw == 0 || tempRaw == 0) return false;

    float cal1 = *TEMPSENSOR_CAL1_ADDR, cal2 = *TEMPSENSOR_CAL2_ADDR, vrefCal = *VREFINT_CAL_ADDR;
    if (cal2 <= cal1 || vrefCal == 0) return false;
    // the calibration's scale: 12 or 16 bit
    float calFull = (cal2 < 4096.0f && vrefCal < 4096.0f) ? 4095.0f : 65535.0f;
    float full = (float)((1u << TEMP_BITS) - 1);

    // VDDA from VREFINT, then the sensor's reading as it would be at the calibration's 3.3 V
    float vdda = 3300.0f * (vrefCal / calFull) / ((float)vrefRaw / full);       // mV
    if (vdda < 2500.0f || vdda > 3700.0f) return false;
    float ts = (float)tempRaw / full * calFull * vdda / 3300.0f;

    *degC = (float)TEMPSENSOR_CAL1_TEMP
          + (ts - cal1) * (float)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1);
    return *degC > -40.0f && *degC < 150.0f;
}
