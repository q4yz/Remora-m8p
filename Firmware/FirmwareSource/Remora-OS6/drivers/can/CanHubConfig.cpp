#include "CanHub.h"
#include "NodeTmc2209.h"
#include "drivers/rgb/rgbColor.h"

#include <stdio.h>
#include <math.h>


void CanHub::reserveBits(uint16_t outputs, uint16_t inputs)
{
    this->usedOutputs |= outputs;
    this->usedInputs |= inputs;
}


bool CanHub::setStatusBit(int bit)
{
    if (bit < 0 || bit > 15)
    {
        printf("CAN: status bit %d out of range 0 ... 15\n", bit);
        return false;
    }
    if (this->usedInputs & (1u << bit))
    {
        printf("CAN: status bit %d, input data bit %d is already used\n", bit, bit);
        return false;
    }
    this->usedInputs |= (uint16_t)(1u << bit);
    this->statusBit = bit;
    printf("CAN: status bit = remora.input.%02d, 1 while all mandatory nodes run\n", bit);
    return true;
}


bool CanHub::addDigitalPin(int node, const char* pinName, bool output, bool invert, uint8_t modifier,
                           bool safeHigh, bool lostHigh, int dataBit)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t pin;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (!canParsePin(pinName, &pin))
    {
        printf("CAN: node %d: invalid pin '%s'\n", node, pinName ? pinName : "");
        return false;
    }
    if (dataBit < 0 || dataBit > 15)
    {
        printf("CAN: node %d: %s, data bit %d out of range 0 ... 15\n", node, pinName, dataBit);
        return false;
    }
    uint16_t bit = (uint16_t)(1u << dataBit);
    if ((output ? this->usedOutputs : this->usedInputs) & bit)
    {
        printf("CAN: node %d: %s, %s data bit %d is already used\n", node, pinName, output ? "output" : "input", dataBit);
        return false;
    }
    if (this->pinUsed(n, pin))
    {
        printf("CAN: node %d: pin %s used twice\n", node, canPinName(pin, name));
        return false;
    }

    uint8_t flags = (uint8_t)((modifier << DPIN_MOD_SHIFT) & DPIN_MOD_MASK);
    if (output) flags |= DPIN_OUTPUT;
    if (invert) flags |= DPIN_INVERT;
    if (safeHigh) flags |= DPIN_SAFE_HIGH;

    // node local bits are numbered in order, the hub maps them onto the LinuxCNC bits
    uint8_t local;
    if (output)
    {
        local = n->outCount;
        n->outBit[n->outCount++] = (uint8_t)dataBit;
        this->usedOutputs |= bit;
    }
    else
    {
        local = n->inCount;
        n->inBit[n->inCount++] = (uint8_t)dataBit;
        n->inMask |= bit;
        if (lostHigh) n->inLost |= bit;
        n->inValues = n->inLost;
        this->usedInputs |= bit;
    }

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_DIGITAL_PIN;
    m[1] = pin;
    m[2] = flags;
    m[3] = local;
    m[4] = 0;
    m[5] = 0;

    printf("CAN: node %d module %d: digital %s %s, LinuxCNC %s bit %d\n", node, n->moduleCount,
           output ? "output" : "input", canPinName(pin, name), output ? "output" : "input", dataBit);
    return true;
}


// a pin of a module record (type, pin, flags, bit, pin 2, pin 3) of the node
bool CanHub::pinUsed(const canNodeEntry_t* n, uint8_t pin)
{
    for (int i = 0; i < n->moduleCount; i++)
    {
        const uint8_t* m = n->modules[i];
        if (m[1] == pin) return true;
        if (m[0] == MODULE_STEPGEN && (m[4] == pin || m[5] == pin)) return true;
        if (m[0] == MODULE_ACCEL && (m[3] == pin || m[4] == pin || m[5] == pin)) return true;
    }
    return false;
}


void CanHub::reserveJoints(uint8_t joints)
{
    this->usedJoints |= joints;
}


bool CanHub::addStepgen(int node, int joint, const char* stepName, const char* dirName, const char* enableName)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t step, dir, enable = CAN_PIN_NONE;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->jointCount >= CAN_NODE_JOINTS)
    {
        printf("CAN: node %d: more than %d joints\n", node, CAN_NODE_JOINTS);
        return false;
    }
    if (joint < 0 || joint >= CAN_HUB_JOINTS)
    {
        printf("CAN: node %d: joint %d out of range 0 ... %d\n", node, joint, CAN_HUB_JOINTS - 1);
        return false;
    }
    if (this->usedJoints & (1u << joint))
    {
        printf("CAN: node %d: joint %d is already used\n", node, joint);
        return false;
    }
    if (!canParsePin(stepName, &step) || !canParsePin(dirName, &dir) ||
        (enableName && *enableName && !canParsePin(enableName, &enable)))
    {
        printf("CAN: node %d: joint %d, invalid step / direction / enable pin\n", node, joint);
        return false;
    }
    uint8_t pins[3] = { step, dir, enable };
    for (int k = 0; k < 3; k++)
    {
        if (pins[k] == CAN_PIN_NONE) continue;
        bool twice = this->pinUsed(n, pins[k]);
        for (int l = 0; l < k; l++) if (pins[l] == pins[k]) twice = true;
        if (twice)
        {
            printf("CAN: node %d: pin %s used twice\n", node, canPinName(pins[k], name));
            return false;
        }
    }

    uint8_t local = n->jointCount;
    n->jointNum[n->jointCount++] = (uint8_t)joint;
    this->usedJoints |= (uint8_t)(1u << joint);

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_STEPGEN;
    m[1] = step;
    m[2] = 0;
    m[3] = local;
    m[4] = dir;
    m[5] = enable;

    char d[6], e[6];
    printf("CAN: node %d module %d: stepgen, LinuxCNC joint %d, step %s, direction %s, enable %s\n", node,
           n->moduleCount, joint, canPinName(step, name), canPinName(dir, d),
           enable == CAN_PIN_NONE ? "none" : canPinName(enable, e));
    return true;
}


bool CanHub::addTmc2209(int node, const char* pinName, float rsense, int address, int current, int microsteps,
                        bool stealth, int stall)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t pin;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->tmcCount >= CAN_NODE_TMC)
    {
        printf("CAN: node %d: more than %d TMC2209\n", node, CAN_NODE_TMC);
        return false;
    }
    if (!canParsePin(pinName, &pin))
    {
        printf("CAN: node %d: TMC2209, invalid RX pin '%s'\n", node, pinName ? pinName : "");
        return false;
    }
    if (this->pinUsed(n, pin))
    {
        printf("CAN: node %d: pin %s used twice\n", node, canPinName(pin, name));
        return false;
    }
    int mstep = 0;
    while (mstep < 8 && (1 << mstep) < microsteps) mstep++;
    int mOhm = (int)(rsense * 1000.0f + 0.5f);
    if ((1 << mstep) != microsteps || address < 0 || address > 3 || current < 10 || current > TMC_CURRENT_MAX ||
        mOhm < 1 || mOhm > 255 || stall < 0 || stall > 255)
    {
        printf("CAN: node %d: TMC2209 %s: RSense 0.001 ... 0.255, Address 0 ... 3, Current 10 ... %d mA, "
               "Microsteps 1, 2, 4 ... 256, Stall sensitivity 0 ... 255\n", node, canPinName(pin, name), TMC_CURRENT_MAX);
        return false;
    }

    n->tmcStatus[n->moduleCount] = TMC_STATUS_NONE;
    n->tmcCount++;

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_TMC2209;
    m[1] = pin;
    m[2] = (uint8_t)(address | (stealth ? TMC_STEALTH : 0) | (mstep << TMC_MSTEP_SHIFT));
    m[3] = (uint8_t)((current + 5) / 10);
    m[4] = (uint8_t)mOhm;
    m[5] = (uint8_t)stall;

    printf("CAN: node %d module %d: TMC2209 UART %s, address %d, %d mA, %d microsteps, %s\n", node, n->moduleCount,
           canPinName(pin, name), address, m[3] * 10, microsteps, stealth ? "StealthChop" : "SpreadCycle");
    return true;
}


void CanHub::reserveVariables(uint8_t variables)
{
    this->usedVariables |= variables;
}


bool CanHub::addThermistor(int node, const char* pinName, int pv, float beta, float r0, float t0, float pullup)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t pin;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->analogCount >= CAN_NODE_ANALOG)
    {
        printf("CAN: node %d: more than %d temperature inputs\n", node, CAN_NODE_ANALOG);
        return false;
    }
    if (!canParsePin(pinName, &pin))
    {
        printf("CAN: node %d: thermistor, invalid pin '%s'\n", node, pinName ? pinName : "");
        return false;
    }
    if (this->pinUsed(n, pin))
    {
        printf("CAN: node %d: pin %s used twice\n", node, canPinName(pin, name));
        return false;
    }
    if (pv < 0 || pv >= CAN_HUB_VARIABLES)
    {
        printf("CAN: node %d: thermistor %s, PV[i] %d out of range 0 ... %d\n", node, canPinName(pin, name), pv,
               CAN_HUB_VARIABLES - 1);
        return false;
    }
    if (this->usedVariables & (1u << pv))
    {
        printf("CAN: node %d: thermistor %s, PV[i] %d is already used\n", node, canPinName(pin, name), pv);
        return false;
    }
    if (!(beta > 0.0f) || !(r0 > 0.0f) || !(pullup > 0.0f))
    {
        printf("CAN: node %d: thermistor %s, beta, r0 and the pullup must be > 0\n", node, canPinName(pin, name));
        return false;
    }

    uint8_t local = n->analogCount++;
    n->analogPv[local] = (uint8_t)pv;
    n->thermBeta[local] = beta;
    n->thermR0[local] = r0;
    n->thermT0[local] = t0;
    n->thermPullup[local] = pullup;
    this->usedVariables |= (uint8_t)(1u << pv);

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_ANALOG_IN;
    m[1] = pin;
    m[2] = 0;
    m[3] = local;
    m[4] = 0;
    m[5] = 0;

    printf("CAN: node %d module %d: thermistor %s, LinuxCNC PV[%d], beta %d, r0 %d, pullup %d\n", node, n->moduleCount,
           canPinName(pin, name), pv, (int)beta, (int)r0, (int)pullup);
    return true;
}


// "x,y,z", "-y, x, z": the sensor axis (0 ... 2) and sign of LinuxCNC's X, Y, Z
static bool parseAxesMap(const char* s, uint8_t axis[3], int8_t sign[3])
{
    if (!s || !*s) s = "x,y,z";
    for (int a = 0; a < 3; a++)
    {
        while (*s == ' ') s++;
        sign[a] = 1;
        if (*s == '-') { sign[a] = -1; s++; }
        char c = *s++;
        if (c >= 'X' && c <= 'Z') c = (char)(c - 'X' + 'x');
        if (c < 'x' || c > 'z') return false;
        axis[a] = (uint8_t)(c - 'x');
        while (*s == ' ') s++;
        if (a < 2 && *s++ != ',') return false;
    }
    return *s == 0;
}


bool CanHub::addAdxl345(int node, const char* csName, const char* sckName, const char* mosiName,
                        const char* misoName, int pvX, int pvY, int pvZ, const char* axesMap, int range, int rate)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->hasAccel)
    {
        printf("CAN: node %d: more than one ADXL345\n", node);
        return false;
    }

    // the pins: the EBB42 / SB2209 ones by default
    const char* names[4] = { csName, sckName, mosiName, misoName };
    static const char* const defaults[4] = { "PB_12", "PB_10", "PB_11", "PB_2" };
    static const char* const what[4] = { "CS", "SCK", "MOSI", "MISO" };
    uint8_t pins[4];
    for (int k = 0; k < 4; k++)
    {
        const char* p = (names[k] && *names[k]) ? names[k] : defaults[k];
        if (!canParsePin(p, &pins[k]))
        {
            printf("CAN: node %d: ADXL345, invalid %s pin '%s'\n", node, what[k], p);
            return false;
        }
        if (this->pinUsed(n, pins[k]))
        {
            printf("CAN: node %d: pin %s used twice\n", node, canPinName(pins[k], name));
            return false;
        }
        for (int l = 0; l < k; l++)
        {
            if (pins[l] != pins[k]) continue;
            printf("CAN: node %d: ADXL345, %s and %s on the same pin %s\n", node, what[l], what[k],
                   canPinName(pins[k], name));
            return false;
        }
    }

    // process variables, none for impact detection only
    int pv[3] = { pvX, pvY, pvZ };
    uint8_t used = 0;
    for (int a = 0; a < 3; a++)
    {
        if (pv[a] < 0) continue;
        if (pv[a] >= CAN_HUB_VARIABLES)
        {
            printf("CAN: node %d: ADXL345, %c PV[i] %d out of range 0 ... %d\n", node, 'X' + a, pv[a],
                   CAN_HUB_VARIABLES - 1);
            return false;
        }
        if ((this->usedVariables | used) & (1u << pv[a]))
        {
            printf("CAN: node %d: ADXL345, %c PV[i] %d is already used\n", node, 'X' + a, pv[a]);
            return false;
        }
        used |= (uint8_t)(1u << pv[a]);
    }

    uint8_t axis[3];
    int8_t sign[3];
    if (!parseAxesMap(axesMap, axis, sign))
    {
        printf("CAN: node %d: ADXL345, \"Axes Map\" '%s' is not like \"x,y,z\" or \"-y,x,z\"\n", node, axesMap);
        return false;
    }

    uint8_t rangeCode;
    switch (range)
    {
        case 2: rangeCode = 0; break;
        case 4: rangeCode = 1; break;
        case 8: rangeCode = 2; break;
        case 16: rangeCode = 3; break;
        default:
            printf("CAN: node %d: ADXL345, \"Range\" %d g, use 2, 4, 8 or 16\n", node, range);
            return false;
    }
    uint8_t rateCode = 0;
    for (int code = ACCEL_RATE_MIN, hz = 100; code <= ACCEL_RATE_MAX; code++, hz *= 2)
    {
        if (rate == hz) rateCode = (uint8_t)code;
    }
    if (!rateCode)
    {
        printf("CAN: node %d: ADXL345, \"Rate\" %d Hz, use 100, 200, 400, 800, 1600 or 3200\n", node, rate);
        return false;
    }

    n->hasAccel = true;
    n->accelModule = n->moduleCount;
    for (int a = 0; a < 3; a++)
    {
        n->accelPv[a] = (int8_t)pv[a];
        n->accelAxis[a] = axis[a];
        n->accelSign[a] = sign[a];
        n->accel[a] = 0.0f;
    }
    n->accelValid = false;
    n->accelStatus = ACCEL_STATUS_NONE;
    n->accelRate = (uint16_t)rate;
    this->usedVariables |= used;

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_ACCEL;
    m[1] = pins[0];
    m[2] = (uint8_t)(rangeCode | (rateCode << ACCEL_RATE_SHIFT));
    m[3] = pins[1];
    m[4] = pins[2];
    m[5] = pins[3];

    printf("CAN: node %d module %d: ADXL345 CS %s, +-%d g, %d Hz, LinuxCNC PV", node, n->moduleCount,
           canPinName(pins[0], name), range, rate);
    for (int a = 0; a < 3; a++)
    {
        if (pv[a] >= 0) printf(" %c[%d]", 'X' + a, pv[a]);
    }
    printf("\n");
    return true;
}


bool CanHub::addImpact(int node, int dataBit, float threshold, int holdMs, int cutoffHz, int peakPv)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;

    if (!n || !n->hasAccel)
    {
        printf("CAN: node %d: impact detection needs the node's ADXL345 module\n", node);
        return false;
    }
    if (n->hasImpact)
    {
        printf("CAN: node %d: impact detection twice\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (dataBit < 0 || dataBit > 15)
    {
        printf("CAN: node %d: \"Impact Bit\" %d out of range 0 ... 15\n", node, dataBit);
        return false;
    }
    uint16_t bit = (uint16_t)(1u << dataBit);
    if (this->usedInputs & bit)
    {
        printf("CAN: node %d: \"Impact Bit\" %d, input bit already used\n", node, dataBit);
        return false;
    }
    int units = (int)lrintf(threshold / IMPACT_G_UNIT);
    if (units < 1 || units > 255)
    {
        printf("CAN: node %d: \"Impact Threshold\" %d.%d g, 0.1 ... 25.5\n", node, (int)threshold,
               (int)(threshold * 10.0f) % 10);
        return false;
    }
    int hold = (holdMs + IMPACT_HOLD_UNIT_MS - 1) / IMPACT_HOLD_UNIT_MS;
    if (hold < 1 || hold > 255)
    {
        printf("CAN: node %d: \"Impact Hold ms\" %d, 10 ... 2550\n", node, holdMs);
        return false;
    }
    int cutoff = cutoffHz / IMPACT_CUTOFF_UNIT_HZ;
    if (cutoff < IMPACT_CUTOFF_MIN || cutoff > 255 || cutoffHz * 10 >= n->accelRate * 4)
    {
        printf("CAN: node %d: \"Impact Cutoff Hz\" %d, %d ... %d (0.4 x the \"Rate\" %d Hz)\n", node, cutoffHz,
               IMPACT_CUTOFF_MIN * IMPACT_CUTOFF_UNIT_HZ, n->accelRate * 4 / 10 - 1, n->accelRate);
        return false;
    }
    if (peakPv >= CAN_HUB_VARIABLES || (peakPv >= 0 && (this->usedVariables & (1u << peakPv))))
    {
        printf("CAN: node %d: \"Impact Peak PV[i]\" %d out of range or already used\n", node, peakPv);
        return false;
    }

    // a node local input bit like a Digital Pin input, 0 while the node is lost (the status bit E-stops)
    uint8_t local = n->inCount;
    n->inBit[n->inCount++] = (uint8_t)dataBit;
    n->inMask |= bit;
    n->inValues = n->inLost;
    this->usedInputs |= bit;
    if (peakPv >= 0) this->usedVariables |= (uint8_t)(1u << peakPv);

    n->hasImpact = true;
    n->impactModule = n->moduleCount;
    n->impactBit = (uint8_t)dataBit;
    n->impactThreshold = units * IMPACT_G_UNIT;
    n->impactPeakPv = (int8_t)(peakPv < 0 ? -1 : peakPv);
    n->impactPeak = 0.0f;
    n->impactCount = 0;

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_IMPACT;
    m[1] = CAN_PIN_NONE;
    m[2] = (uint8_t)units;
    m[3] = local;
    m[4] = (uint8_t)hold;
    m[5] = (uint8_t)cutoff;

    printf("CAN: node %d module %d: impact detection, LinuxCNC input bit %d, %d.%d g above %d Hz, hold %d ms",
           node, n->moduleCount, dataBit, units / 10, units % 10, cutoff * IMPACT_CUTOFF_UNIT_HZ,
           hold * IMPACT_HOLD_UNIT_MS);
    if (peakPv >= 0) printf(", peak in PV[%d]", peakPv);
    printf("\n");
    return true;
}


void CanHub::reserveSetPoints(uint8_t setPoints)
{
    this->usedSetPoints |= setPoints;
}


bool CanHub::addPwm(int node, const char* pinName, int sp, int pwmMax, int periodUs, int safeDuty)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t pin;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->pwmCount >= CAN_NODE_PWM)
    {
        printf("CAN: node %d: more than %d PWM outputs\n", node, CAN_NODE_PWM);
        return false;
    }
    if (!canParsePin(pinName, &pin))
    {
        printf("CAN: node %d: PWM, invalid pin '%s'\n", node, pinName ? pinName : "");
        return false;
    }
    if (this->pinUsed(n, pin))
    {
        printf("CAN: node %d: pin %s used twice\n", node, canPinName(pin, name));
        return false;
    }
    if (sp < 0 || sp >= CAN_HUB_VARIABLES)
    {
        printf("CAN: node %d: PWM %s, SP[i] %d out of range 0 ... %d\n", node, canPinName(pin, name), sp,
               CAN_HUB_VARIABLES - 1);
        return false;
    }
    if (this->usedSetPoints & (1u << sp))
    {
        printf("CAN: node %d: PWM %s, SP[i] %d is already used\n", node, canPinName(pin, name), sp);
        return false;
    }
    uint32_t period = (uint32_t)periodUs / (1000000u / CAN_NODE_BASE_FREQ);
    if (periodUs <= 0 || period < CAN_PWM_MIN_PERIOD || period > 0xFFFF || pwmMax < 1 || pwmMax > 255 ||
        safeDuty < 0 || safeDuty > 100)
    {
        printf("CAN: node %d: PWM %s: Period us %d ... %d, PWM Max 1 ... 255, Safe Duty 0 ... 100\n", node,
               canPinName(pin, name), CAN_PWM_MIN_PERIOD * (1000000 / CAN_NODE_BASE_FREQ),
               0xFFFF * (1000000 / CAN_NODE_BASE_FREQ));
        return false;
    }

    uint8_t local = n->pwmCount++;
    n->pwmSp[local] = (uint8_t)sp;
    n->pwmMax[local] = (uint8_t)pwmMax;
    this->usedSetPoints |= (uint8_t)(1u << sp);

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_PWM;
    m[1] = pin;
    m[2] = (uint8_t)safeDuty;
    m[3] = local;
    m[4] = (uint8_t)period;
    m[5] = (uint8_t)(period >> 8);

    printf("CAN: node %d module %d: PWM %s, LinuxCNC SP[%d], %d Hz, PWM Max %d, safe duty %d %%\n", node,
           n->moduleCount, canPinName(pin, name), sp, (int)(1000000 / periodUs), pwmMax, safeDuty);
    return true;
}


bool CanHub::addRgb(int node, const char* pinName, int sp, int first, int count, int leds, const char* orderName)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    uint8_t pin;
    char name[6];

    if (!n)
    {
        printf("CAN: module for node %d, which is not configured\n", node);
        return false;
    }
    if (n->moduleCount >= CAN_MODULES_MAX)
    {
        printf("CAN: node %d: more than %d modules\n", node, CAN_MODULES_MAX);
        return false;
    }
    if (n->rgbCount >= CAN_NODE_RGB)
    {
        printf("CAN: node %d: more than %d RGB segments\n", node, CAN_NODE_RGB);
        return false;
    }
    if (!canParsePin(pinName, &pin))
    {
        printf("CAN: node %d: RGB, invalid pin '%s'\n", node, pinName ? pinName : "");
        return false;
    }
    int order = rgbOrderCode(orderName);
    if (order < 0 || leds < 1 || leds > RGB_MAX_LEDS || first < 1 || count < 1 || first - 1 + count > leds)
    {
        printf("CAN: node %d: RGB %s: Chain Count 1 ... %d, segment First %d Count %d inside it, "
               "Color Order R, G, B once each, W once for RGBW (GRB, GRBW, ...)\n", node, canPinName(pin, name),
               RGB_MAX_LEDS, first, count);
        return false;
    }

    // segments of one chain share the pin (and its colour order), any other module must not use it
    int chains = 0;
    bool chainKnown = false;
    for (int i = 0; i < n->moduleCount; i++)
    {
        const uint8_t* m = n->modules[i];
        bool first_of_pin = true;
        for (int k = 0; k < i; k++)
        {
            if (n->modules[k][0] == MODULE_RGB && n->modules[k][1] == m[1]) first_of_pin = false;
        }
        if (m[0] == MODULE_RGB && first_of_pin) chains++;
        if (m[1] != pin &&
            !(m[0] == MODULE_STEPGEN && (m[4] == pin || m[5] == pin)) &&
            !(m[0] == MODULE_ACCEL && (m[3] == pin || m[4] == pin || m[5] == pin))) continue;
        if (m[0] != MODULE_RGB)
        {
            printf("CAN: node %d: pin %s used twice\n", node, canPinName(pin, name));
            return false;
        }
        if (m[2] != (uint8_t)order)
        {
            printf("CAN: node %d: RGB %s: two colour orders on one chain\n", node, canPinName(pin, name));
            return false;
        }
        chainKnown = true;
    }
    if (!chainKnown && chains >= CAN_NODE_RGB_CHAINS)
    {
        printf("CAN: node %d: more than %d RGB chains\n", node, CAN_NODE_RGB_CHAINS);
        return false;
    }
    if (sp < 0 || sp >= CAN_HUB_VARIABLES)
    {
        printf("CAN: node %d: RGB %s, SP[i] %d out of range 0 ... %d\n", node, canPinName(pin, name), sp,
               CAN_HUB_VARIABLES - 1);
        return false;
    }
    if (this->usedSetPoints & (1u << sp))
    {
        printf("CAN: node %d: RGB %s, SP[i] %d is already used\n", node, canPinName(pin, name), sp);
        return false;
    }

    uint8_t local = n->rgbCount++;
    n->rgbSp[local] = (uint8_t)sp;
    this->usedSetPoints |= (uint8_t)(1u << sp);

    uint8_t* m = n->modules[n->moduleCount++];
    m[0] = MODULE_RGB;
    m[1] = pin;
    m[2] = (uint8_t)order;
    m[3] = local;
    m[4] = (uint8_t)(first - 1);
    m[5] = (uint8_t)count;

    char orderText[5];
    printf("CAN: node %d module %d: RGB %s, LEDs %d ... %d, %s, LinuxCNC SP[%d]\n", node, n->moduleCount,
           canPinName(pin, name), first, first + count - 1, rgbOrderName((uint8_t)order, orderText), sp);
    return true;
}
