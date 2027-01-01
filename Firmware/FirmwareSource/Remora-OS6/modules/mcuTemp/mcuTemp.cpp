#include "mcuTemp.h"

#ifdef MCU_TEMP_SUPPORTED
#include "drivers/mcuTemp/mcuTempSensor.h"
#endif

volatile bool mcuShutdown = false;
volatile float mcuTemperature = 0.0f;

static McuTemp* guard = nullptr;
static volatile bool warned = false;    // MCU_TEMP_WARNING reached, for the console
static volatile bool sensorFault = false;


// A temperature as text with one decimal ("30.7", "-12.3"), without %f: a target built without
// float printf prints %f literally and takes a following %s from the float's bytes (a HardFault).
static const char* degText(float t, char* buf, size_t size)
{
    int tenths = (int)(t * 10.0f + (t < 0.0f ? -0.5f : 0.5f));
    const char* sign = tenths < 0 ? "-" : "";
    if (tenths < 0) tenths = -tenths;
    snprintf(buf, size, "%s%d.%d", sign, tenths / 10, tenths % 10);
    return buf;
}


/***********************************************************************
                MODULE CONFIGURATION AND CREATION FROM JSON
************************************************************************/

void startMcuTempGuard()
{
#ifdef MCU_TEMP_SUPPORTED
    if (guard) return;
    printf("MCU over temperature shutdown at %d degC\n", (int)MCU_TEMP_SHUTDOWN);
    guard = new McuTemp(txData.header);
    servoThread->registerModule(guard);
#endif
}


void createMcuTemperature()
{
    const char* comment = module["Comment"] | "MCU";
    int pv = module["PV[i]"] | -1;
    printf("%s\n", comment);

#ifdef MCU_TEMP_SUPPORTED
    if (pv < 0 || pv >= VARIABLES)
    {
        printf("MCU Temperature: PV[i] %d out of range 0 ... %d\n", pv, VARIABLES - 1);
        return;
    }
    startMcuTempGuard();
    ptrProcessVariable[pv] = &txData.processVariable[pv];
    guard->setFeedback(ptrProcessVariable[pv]);
    printf("MCU temperature to LinuxCNC PV[%d]\n", pv);
#else
    printf("MCU Temperature: not supported on this MCU family yet (no sensor driver)\n");
#endif
}


void reportMcuTemp()
{
    static bool shutdownReported = false, warningReported = false;

    if (mcuShutdown && !shutdownReported)
    {
        shutdownReported = true;
        if (sensorFault)
            printf("\nMCU SHUTDOWN: no plausible reading from the MCU temperature sensor, outputs off until reset\n");
        else
        {
            char t[16];
            printf("\nMCU SHUTDOWN: MCU at %s degC (limit %d degC), outputs off until reset\n",
                   degText(mcuTemperature, t, sizeof t), (int)MCU_TEMP_SHUTDOWN);
        }
    }
    else if (warned && !warningReported)
    {
        warningReported = true;
        char t[16];
        printf("\nWARNING: MCU at %s degC, shutdown at %d degC\n",
               degText(mcuTemperature, t, sizeof t), (int)MCU_TEMP_SHUTDOWN);
    }
}


/***********************************************************************
                METHOD DEFINITIONS
************************************************************************/

McuTemp::McuTemp(volatile int32_t &ptrTxHeader) :
    Module(servo_freq, MCU_TEMP_UPDATE_HZ),
    ptrFeedback(nullptr),
    ptrTxHeader(&ptrTxHeader),
    filtered(0.0f),
    overCount(0),
    faultCount(0),
    pending(0)
{
#ifdef MCU_TEMP_SUPPORTED
    mcuTempSensorInit();

    bool valid;
    float initial = this->read(valid);
    if (valid)
    {
        this->filtered = initial;
        mcuTemperature = this->filtered;
    }
    char t[16];
    printf("MCU temperature %s degC%s\n", degText(initial, t, sizeof t), valid ? "" : " (implausible)");
#endif
}


// one reading in degC; valid: the sensor answered and the value is plausible
float McuTemp::read(bool &valid)
{
    valid = false;
#ifdef MCU_TEMP_SUPPORTED
    float t = 0.0f;
    if (!mcuTempSensorRead(&t)) return 0.0f;
    if (t < -40.0f || t > 150.0f) return t;

    valid = true;
    return t;
#else
    return 0.0f;
#endif
}


void McuTemp::update()
{
    // every servo period: the shutdown header wins over the eStop module and the comms default
    if (mcuShutdown) *this->ptrTxHeader = PRU_OVERTEMP;
    // a reading postponed by slowUpdate() (sensor paths were off): update() runs right after
    // slowUpdate() in the same period, the reading is in the next one, >= 1 ms after switching on
    else if (this->pending && --this->pending == 0) this->slowUpdate();
}


void McuTemp::slowUpdate()
{
    if (mcuShutdown) return;            // latched until reset

#ifdef MCU_TEMP_SUPPORTED
    // switched off by a thermistor read: on now, read in the next servo period (sensor start-up).
    // If the sensor never becomes ready (e.g. failed ADC init), still count toward sensorFault.
    if (!mcuTempSensorReady())
    {
        this->pending = 2;
        if (++this->faultCount >= MCU_TEMP_FAULT_READINGS)
        {
            sensorFault = true;
            mcuShutdown = true;
            *this->ptrTxHeader = PRU_OVERTEMP;
        }
        return;
    }
    this->pending = 0;
#endif

    bool valid;
    float t = this->read(valid);

    if (!valid)
    {
        if (++this->faultCount >= MCU_TEMP_FAULT_READINGS)
        {
            sensorFault = true;
            mcuShutdown = true;
            *this->ptrTxHeader = PRU_OVERTEMP;
        }
        return;
    }
    this->faultCount = 0;

    // light filtering against ADC noise, a single reading over the limit does not trip
    this->filtered += (t - this->filtered) * 0.5f;
    mcuTemperature = this->filtered;
    if (this->ptrFeedback) *this->ptrFeedback = this->filtered;

    if (this->filtered >= MCU_TEMP_WARNING) warned = true;

    if (this->filtered >= MCU_TEMP_SHUTDOWN)
    {
        if (++this->overCount >= MCU_TEMP_TRIP_READINGS)
        {
            mcuShutdown = true;
            *this->ptrTxHeader = PRU_OVERTEMP;
        }
    }
    else
    {
        this->overCount = 0;
    }
}
