#include "analogIn.h"

/***********************************************************************
                MODULE CONFIGURATION AND CREATION FROM JSON
************************************************************************/

void createAnalogIn()
{
    printf("Make Analog In measurement object\n");
    const char* comment = module["Comment"] | "";
    printf("%s\n", comment);

    int pv = module["PV[i]"] | -1;
    const char* pinSensor = module["Pin"] | "";
    int updateHz = module["Update Hz"] | 20;
    float scale = module["Scale"] | 1.0f;
    float offset = module["Offset"] | 0.0f;

    if (pv < 0 || pv >= VARIABLES)
    {
        printf("Error - Analog In PV[i] %d out of range\n", pv);
        return;
    }
    if (!pinSensor[0])
    {
        printf("Error - Analog In missing Pin\n");
        return;
    }
    if (updateHz < 1) updateHz = 1;
    if (updateHz > 200) updateHz = 200;

    ptrProcessVariable[pv] = &txData.processVariable[pv];

    Module* analogIn = new AnalogInModule(*ptrProcessVariable[pv], PRU_SERVOFREQ, updateHz, pinSensor, scale, offset);
    servoThread->registerModule(analogIn);
}

/***********************************************************************
*                METHOD DEFINITIONS                                    *
************************************************************************/

AnalogInModule::AnalogInModule(volatile float &ptrFeedback, int32_t threadFreq, int32_t slowUpdateFreq,
                               std::string pinName, float scale, float offset) :
    Module(threadFreq, slowUpdateFreq),
    ptrFeedback(&ptrFeedback),
    pinName(pinName),
    scale(scale),
    offset(offset)
{
    printf("Creating Analog In @ pin %s\n", this->pinName.c_str());
    this->pinObj = new Pin(this->pinName, INPUT);
    this->adc = new AnalogIn(this->pinObj->pinToPinName());

    // Prime the ADC before the servo thread starts.
    this->slowUpdate();
    this->slowUpdate();
}

void AnalogInModule::update()
{
    return;
}

void AnalogInModule::slowUpdate()
{
    float raw = this->adc->read();
    *(this->ptrFeedback) = raw * this->scale + this->offset;
}
