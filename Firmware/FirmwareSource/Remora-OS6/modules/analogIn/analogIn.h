#ifndef ANALOGIN_H
#define ANALOGIN_H

#include "mbed.h"
#include "modules/module.h"
#include "drivers/pin/pin.h"
#include "extern.h"

void createAnalogIn(void);

// Generic normalized analog input (0.0 .. 1.0) on any ADC-capable pin.
// Writes to the configured PV[i] slot at `Update Hz` (default 20 Hz).
class AnalogInModule : public Module
{
    private:
        volatile float* ptrFeedback;
        std::string pinName;
        Pin* pinObj;
        AnalogIn* adc;
        float scale;
        float offset;

    public:
        AnalogInModule(volatile float&, int32_t, int32_t, std::string, float, float);
        virtual void update(void);
        virtual void slowUpdate(void);
};

#endif
