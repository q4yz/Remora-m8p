#include "CanNode.h"
#include "canNodeIo.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

// Firmware/build.sh sets both
#ifndef REMORA_GIT_COMMIT
#define REMORA_GIT_COMMIT   0
#endif
#ifndef REMORA_GIT_DIRTY
#define REMORA_GIT_DIRTY    0
#endif


bool CanNode::sendLssReply()
{
    canLssReply_t reply;
    memcpy(reply.uuid, this->uuid, 6);
    reply.state = this->state;
    reply.node = this->node;

    canFrame_t f;
    f.id = CAN_EXTID_LSS_REPLY | canUuidLow24(this->uuid);     // unique: replies arbitrate cleanly
    f.extended = true;
    f.len = sizeof(reply);
    memcpy(f.data, &reply, sizeof(reply));
    return this->can->send(f);
}


void CanNode::sendConfigReply(uint8_t cmd, uint8_t index, uint8_t status, uint8_t detail)
{
    canConfigReply_t reply = { cmd, index, status, detail };

    canFrame_t f;
    f.id = CAN_ID_CONFIG_REPLY + this->node;
    f.extended = false;
    f.len = sizeof(reply);
    memcpy(f.data, &reply, sizeof(reply));
    this->can->send(f);
}


void CanNode::handleLss(const canFrame_t& frame)
{
    if (frame.len < 1) return;

    switch (frame.data[0])
    {
        case LSS_IDENTIFY:
        {
            bool sent = this->sendLssReply();
            printf("LSS: IDENTIFY from the hub, reply %s\n", sent ? "queued" : "NOT sent (TX queue full)");
            break;
        }

        case LSS_ASSIGN:
            if (frame.len == 8 && !memcmp(&frame.data[1], this->uuid, 6))
            {
                uint8_t n = frame.data[7];
                if (n > CAN_NODE_MAX) n = 0;

                // a new number: the configuration belonged to the old one
                if (n != this->node || this->state == NODE_STATE_UNASSIGNED)
                {
                    this->releaseModules();
                    this->node = n;
                    this->state = n ? NODE_STATE_PREOP : NODE_STATE_UNASSIGNED;
                }
                this->sendLssReply();                           // confirm
                printf("LSS: ASSIGN, node number %d\n", this->node);
            }
            break;
    }
}


/***********************************************************************
    Configuration transfer (phase 2)
************************************************************************/

// the pins a module uses
#define MODULE_PINS_MAX     4
static int modulePins(const canNodeModule_t& m, uint8_t pins[MODULE_PINS_MAX])
{
    pins[0] = m.pin;
    if (m.type == MODULE_ACCEL)
    {
        pins[1] = m.bit;                    // SCK
        pins[2] = m.dirPin;                 // MOSI
        pins[3] = m.enablePin;              // MISO
        return 4;
    }
    if (m.type == MODULE_IMPACT) return 0;  // no pin, the accelerometer's samples
    if (m.type != MODULE_STEPGEN && m.type != MODULE_POS_MOTOR) return 1;
    pins[1] = m.dirPin;
    if (m.enablePin == CAN_PIN_NONE) return 2;
    pins[2] = m.enablePin;
    return 3;
}


// on an error m.pin is the pin concerned (CONFIG REPLY detail)
uint8_t CanNode::checkModule(const canFrame_t& frame, canNodeModule_t& m)
{
    m.type = frame.data[2];
    m.pin = frame.data[3];
    m.flags = frame.data[4];
    m.bit = frame.data[5];
    m.dirPin = frame.data[6];
    m.enablePin = frame.data[7];

    if (m.type == MODULE_DIGITAL_PIN)
    {
        if (m.bit > 15) return CFG_ERR_BIT;
    }
    else if (m.type == MODULE_STEPGEN)
    {
        if (m.bit >= CAN_NODE_JOINTS) return CFG_ERR_JOINT;
    }
    else if (m.type == MODULE_POS_MOTOR)
    {
        if (m.bit >= CAN_NODE_POS_MOTORS) return CFG_ERR_JOINT;
    }
    else if (m.type == MODULE_TMC2209)
    {
        if ((m.flags >> TMC_MSTEP_SHIFT) > 8 || m.bit == 0 || m.bit > TMC_CURRENT_MAX / 10 || m.dirPin == 0)
        {
            return CFG_ERR_VALUE;
        }
        int drivers = 0;
        for (int i = 0; i < this->pendingCount; i++) if (this->pending[i].type == MODULE_TMC2209) drivers++;
        if (drivers >= CAN_NODE_TMC) return CFG_ERR_FULL;
    }
    else if (m.type == MODULE_ANALOG_IN)
    {
        if (m.bit >= CAN_NODE_ANALOG) return CFG_ERR_VALUE;
        if (canIoPinExists(m.pin) && !canIoPinReserved(m.pin) && !canIoAnalogCapable(m.pin)) return CFG_ERR_NOT_ANALOG;
    }
    else if (m.type == MODULE_PWM)
    {
        uint16_t period = (uint16_t)(m.dirPin | (m.enablePin << 8));
        if (m.bit >= CAN_NODE_PWM || m.flags > 100 || period < CAN_PWM_MIN_PERIOD) return CFG_ERR_VALUE;
    }
    else if (m.type == MODULE_RGB)
    {
        // pin, colour order, local segment, first LED, LEDs
        if (m.bit >= CAN_NODE_RGB || m.flags >= RGB_ORDERS || m.enablePin == 0 ||
            m.dirPin + m.enablePin > RGB_MAX_LEDS) return CFG_ERR_VALUE;
        if (canIoPinExists(m.pin) && !canIoPinReserved(m.pin) && !canIoRgbCapable(m.pin)) return CFG_ERR_NOT_RGB;

        // the segments on one pin are one chain with one colour order, CAN_NODE_RGB_CHAINS pins
        int chains = 0;
        bool known = false;
        for (int i = 0; i < this->pendingCount; i++)
        {
            const canNodeModule_t& p = this->pending[i];
            if (p.type != MODULE_RGB) continue;
            if (p.pin == m.pin)
            {
                if (p.flags != m.flags) return CFG_ERR_VALUE;
                known = true;
                continue;
            }
            bool firstOfPin = true;
            for (int k = 0; k < i; k++)
            {
                if (this->pending[k].type == MODULE_RGB && this->pending[k].pin == p.pin) firstOfPin = false;
            }
            if (firstOfPin) chains++;
        }
        if (!known && chains >= CAN_NODE_RGB_CHAINS) return CFG_ERR_FULL;
    }
    else if (m.type == MODULE_ACCEL)
    {
        // CS, flags, SCK, MOSI, MISO; one per node
        uint8_t rate = (uint8_t)(m.flags >> ACCEL_RATE_SHIFT);
        if (rate < ACCEL_RATE_MIN || rate > ACCEL_RATE_MAX || (m.flags & 0x0C)) return CFG_ERR_VALUE;
        for (int i = 0; i < this->pendingCount; i++) if (this->pending[i].type == MODULE_ACCEL) return CFG_ERR_FULL;
        const uint8_t spiPins[3] = { m.bit, m.dirPin, m.enablePin };
        bool pinsOk = true;
        for (int k = 0; k < 3; k++) pinsOk &= canIoPinExists(spiPins[k]) && !canIoPinReserved(spiPins[k]);
        if (pinsOk && !canIoSpiCapable(m.bit, m.dirPin, m.enablePin)) return CFG_ERR_NOT_SPI;
    }
    else if (m.type == MODULE_IMPACT)
    {
        // threshold, local input bit, hold, cutoff: after the node's accelerometer, one per node
        const canNodeModule_t* accel = nullptr;
        for (int i = 0; i < this->pendingCount; i++)
        {
            if (this->pending[i].type == MODULE_ACCEL) accel = &this->pending[i];
            if (this->pending[i].type == MODULE_IMPACT) return CFG_ERR_FULL;
        }
        if (!accel) return CFG_ERR_VALUE;
        if (m.bit > 15) return CFG_ERR_BIT;
        uint32_t rate = 3200u >> (ACCEL_RATE_MAX - (accel->flags >> ACCEL_RATE_SHIFT));
        if (m.flags == 0 || m.dirPin == 0 || m.enablePin < IMPACT_CUTOFF_MIN ||
            (uint32_t)m.enablePin * IMPACT_CUTOFF_UNIT_HZ * 10 >= rate * 4) return CFG_ERR_VALUE;
    }
    else return CFG_ERR_TYPE;

    uint8_t pins[MODULE_PINS_MAX], used[MODULE_PINS_MAX];
    int count = modulePins(m, pins);
    for (int k = 0; k < count; k++)
    {
        uint8_t pin = pins[k];
        if (!canIoPinExists(pin)) { m.pin = pin; return CFG_ERR_PIN; }
        if (canIoPinReserved(pin)) { m.pin = pin; return CFG_ERR_RESERVED; }
        for (int l = 0; l < k; l++) if (pins[l] == pin) { m.pin = pin; return CFG_ERR_PIN_USED; }
    }

    for (int i = 0; i < this->pendingCount; i++)
    {
        const canNodeModule_t& p = this->pending[i];
        int n = modulePins(p, used);
        bool sameChain = p.type == MODULE_RGB && m.type == MODULE_RGB && p.pin == m.pin;   // checked above
        for (int k = 0; k < count && !sameChain; k++)
        {
            for (int l = 0; l < n; l++)
            {
                if (used[l] != pins[k]) continue;
                // Multiple position-target motors may share one enable pin (e.g. Creality V4.3.1 PC_3)
                bool sharedEnable = (p.type == MODULE_POS_MOTOR && m.type == MODULE_POS_MOTOR &&
                                     k == 2 && l == 2);
                if (!sharedEnable) { m.pin = pins[k]; return CFG_ERR_PIN_USED; }
            }
        }
        // the impact output is a local input bit like a digital input's
        bool pInput = (p.type == MODULE_DIGITAL_PIN && !(p.flags & DPIN_OUTPUT)) || p.type == MODULE_IMPACT;
        bool mInput = (m.type == MODULE_DIGITAL_PIN && !(m.flags & DPIN_OUTPUT)) || m.type == MODULE_IMPACT;
        if (p.type != m.type && pInput && mInput && p.bit == m.bit) return CFG_ERR_BIT;
        if (p.type != m.type || p.bit != m.bit || m.type == MODULE_TMC2209 || m.type == MODULE_ACCEL ||
            m.type == MODULE_IMPACT) continue;
        if (m.type == MODULE_STEPGEN || m.type == MODULE_POS_MOTOR) return CFG_ERR_JOINT;
        if (m.type == MODULE_ANALOG_IN || m.type == MODULE_PWM || m.type == MODULE_RGB) return CFG_ERR_VALUE;
        if ((p.flags & DPIN_OUTPUT) == (m.flags & DPIN_OUTPUT)) return CFG_ERR_BIT;
    }
    return CFG_OK;
}


void CanNode::handleConfig(const canFrame_t& frame)
{
    if (frame.len != 8) return;

    canConfigFrame_t c;
    memcpy(&c, frame.data, sizeof(c));
    char name[6];

    switch (c.cmd)
    {
        case CFG_INFO:
        {
            const uint32_t commit = REMORA_GIT_COMMIT;
            canFrame_t f;
            f.id = CAN_ID_CONFIG_REPLY + this->node;
            f.extended = false;
            f.len = 8;
            f.data[0] = CFG_INFO;
            f.data[1] = 0;
            f.data[2] = CFG_OK;
            memcpy(&f.data[3], &commit, 4);
            f.data[7] = REMORA_GIT_DIRTY ? CFG_INFO_DIRTY : 0;
            this->can->send(f);
            return;
        }

        case CFG_BEGIN:
            if (c.index > CAN_MODULES_MAX)
            {
                this->receiving = false;
                this->sendConfigReply(CFG_BEGIN, c.index, CFG_ERR_FULL, CAN_MODULES_MAX);
                return;
            }
            // a new configuration replaces the running one
            if (this->moduleCount || this->state == NODE_STATE_RUNNING || this->state == NODE_STATE_SAFE)
            {
                this->releaseModules();
                this->state = NODE_STATE_PREOP;
            }
            this->pendingCount = 0;
            this->expectedCount = c.index;
            this->checksum = 0;
            this->receiving = true;
            this->sendConfigReply(CFG_BEGIN, c.index, CFG_OK, 0);
            printf("CONFIG: %d module(s) from the hub\n", c.index);
            return;

        case CFG_MODULE:
        {
            if (this->receiving && this->pendingCount && c.index + 1 == this->pendingCount)
            {
                this->sendConfigReply(CFG_MODULE, c.index, CFG_OK, 0);     // repeated, the hub missed the reply
                return;
            }
            if (!this->receiving || c.index != this->pendingCount || this->pendingCount >= this->expectedCount)
            {
                this->receiving = false;
                this->sendConfigReply(CFG_MODULE, c.index, CFG_ERR_SEQUENCE, 0);
                return;
            }

            canNodeModule_t m;
            uint8_t status = this->checkModule(frame, m);
            if (status != CFG_OK)
            {
                this->receiving = false;
                this->sendConfigReply(CFG_MODULE, c.index, status, m.pin);
                printf("CONFIG: module %d (%s) rejected: %s\n", c.index + 1, canPinName(m.pin, name), canConfigError(status));
                return;
            }

            this->pending[this->pendingCount++] = m;
            this->checksum = canConfigChecksum(this->checksum, &frame.data[2]);
            this->sendConfigReply(CFG_MODULE, c.index, CFG_OK, 0);
            if (m.type == MODULE_STEPGEN)
            {
                char dir[6], enable[6];
                printf("CONFIG: module %d: stepgen joint %d, step %s, direction %s, enable %s\n", c.index + 1, m.bit,
                       canPinName(m.pin, name), canPinName(m.dirPin, dir),
                       m.enablePin == CAN_PIN_NONE ? "none" : canPinName(m.enablePin, enable));
            }
            else if (m.type == MODULE_ANALOG_IN)
            {
                printf("CONFIG: module %d: analog input %d, %s\n", c.index + 1, m.bit, canPinName(m.pin, name));
            }
            else if (m.type == MODULE_PWM)
            {
                printf("CONFIG: module %d: PWM %d, %s, period %d ticks, safe duty %d %%\n", c.index + 1, m.bit,
                       canPinName(m.pin, name), m.dirPin | (m.enablePin << 8), m.flags);
            }
            else if (m.type == MODULE_RGB)
            {
                char orderName[5];
                printf("CONFIG: module %d: RGB segment %d, %s, LEDs %d ... %d, %s\n", c.index + 1, m.bit,
                       canPinName(m.pin, name), m.dirPin + 1, m.dirPin + m.enablePin,
                       rgbOrderName(m.flags, orderName));
            }
            else if (m.type == MODULE_ACCEL)
            {
                char sck[6], mosi[6], miso[6];
                printf("CONFIG: module %d: ADXL345 CS %s, SCK %s, MOSI %s, MISO %s, +-%d g, rate code 0x%x\n",
                       c.index + 1, canPinName(m.pin, name), canPinName(m.bit, sck), canPinName(m.dirPin, mosi),
                       canPinName(m.enablePin, miso), 2 << (m.flags & ACCEL_RANGE_MASK), m.flags >> ACCEL_RATE_SHIFT);
            }
            else if (m.type == MODULE_IMPACT)
            {
                printf("CONFIG: module %d: impact detection, input %d, threshold %d.%d g, hold %d ms, high-pass %d Hz\n",
                       c.index + 1, m.bit, m.flags / 10, m.flags % 10, m.dirPin * IMPACT_HOLD_UNIT_MS,
                       m.enablePin * IMPACT_CUTOFF_UNIT_HZ);
            }
            else if (m.type == MODULE_TMC2209)
            {
                printf("CONFIG: module %d: TMC2209 UART %s, address %d, %d mA, %d microsteps, %s, stall %d\n",
                       c.index + 1, canPinName(m.pin, name), m.flags & TMC_ADDR_MASK, m.bit * 10,
                       1 << (m.flags >> TMC_MSTEP_SHIFT), (m.flags & TMC_STEALTH) ? "StealthChop" : "SpreadCycle",
                       m.enablePin);
            }
            else
            {
                printf("CONFIG: module %d: digital %s %s, bit %d\n", c.index + 1,
                       (m.flags & DPIN_OUTPUT) ? "output" : "input", canPinName(m.pin, name), m.bit);
            }
            return;
        }

        case CFG_END:
        {
            uint16_t sum = (uint16_t)(c.type | (c.data[0] << 8));

            if (!this->receiving)
            {
                // repeated END, the hub missed the reply
                bool done = (this->state == NODE_STATE_RUNNING || this->state == NODE_STATE_SAFE) && c.index == this->moduleCount;
                this->sendConfigReply(CFG_END, c.index, done ? CFG_OK : CFG_ERR_SEQUENCE, 0);
                return;
            }
            this->receiving = false;

            if (c.index != this->pendingCount || this->pendingCount != this->expectedCount || sum != this->checksum)
            {
                this->sendConfigReply(CFG_END, c.index, CFG_ERR_CHECKSUM, 0);
                printf("CONFIG: checksum error\n");
                return;
            }

            this->applyConfig();
            this->sendConfigReply(CFG_END, c.index, CFG_OK, 0);
            printf("CONFIG: done, %d module(s), running\n", this->moduleCount);
            this->printOutputs("CONFIG");
            return;
        }
    }
}


void CanNode::applyConfig()
{
    memcpy(this->modules, this->pending, sizeof(this->modules));
    this->moduleCount = this->pendingCount;

    // outputs start in their safe state until the first COMMAND, drivers disabled until the first JOINT
    this->safe = false;                         // the safe timeout starts with the configuration
    this->setSafe(true);
    this->outputs = 0;
    this->jointCount = 0;
    this->analogCount = 0;
    this->pwmCount = 0;
    this->rgbChainCount = 0;
    this->rgbCount = 0;
    this->impactOn = false;
    for (int i = 0; i < this->moduleCount; i++)
    {
        const canNodeModule_t& m = this->modules[i];
        if (m.type == MODULE_ACCEL)
        {
            this->accel.setup(m.pin, m.bit, m.dirPin, m.enablePin, m.flags);
            this->accelModule = (uint8_t)i;
            if (!this->accel.start(this->now)) printf("ADXL345: no SPI on its pins\n");
            else printf("ADXL345: %s, device ID 0x%02x\n", accelStatusText(this->accel.getStatus()),
                        this->accel.getDeviceId());
            this->lastAccel = this->now;
            this->lastAccelEmcy = this->now - CAN_EMCY_REPEAT_MS;      // status right away
            this->accelFrames = 0;
            continue;
        }
        if (m.type == MODULE_IMPACT)
        {
            // after MODULE_ACCEL (checkModule): the sensor runs already
            uint32_t rate = 3200u >> (ACCEL_RATE_MAX - (this->accel.getFlags() >> ACCEL_RATE_SHIFT));
            uint16_t threshold = (uint16_t)lrintf(m.flags * IMPACT_G_UNIT / ACCEL_G_PER_COUNT);
            this->accel.setImpact(threshold, (uint16_t)(m.dirPin * IMPACT_HOLD_UNIT_MS),
                                  (uint16_t)(m.enablePin * IMPACT_CUTOFF_UNIT_HZ), (uint16_t)rate);
            this->impactModule = (uint8_t)i;
            this->impactBit = m.bit;
            this->impactOn = true;
            continue;
        }
        if (m.type == MODULE_RGB)
        {
            int c = 0;
            while (c < this->rgbChainCount && this->rgbChain[c].pin != m.pin) c++;
            canNodeRgbChain_t& chain = this->rgbChain[c];
            if (c == this->rgbChainCount)
            {
                chain.pin = m.pin;
                chain.order = m.flags;
                chain.leds = 0;
                chain.dirty = true;
                chain.lastSend = this->now;
                this->rgbChainCount++;
            }
            if (m.dirPin + m.enablePin > chain.leds) chain.leds = (uint8_t)(m.dirPin + m.enablePin);
            canNodeRgbSegment_t& s = this->rgbSeg[m.bit];
            s.chain = (uint8_t)c;
            s.first = m.dirPin;
            s.count = m.enablePin;
            s.color = 0;
            if (m.bit + 1 > this->rgbCount) this->rgbCount = (uint8_t)(m.bit + 1);
            continue;
        }
        if (m.type == MODULE_PWM)
        {
            canNodePwm_t& p = this->pwm[m.bit];
            p.pin = m.pin;
            p.period = (uint16_t)(m.dirPin | (m.enablePin << 8));
            p.safeDuty = m.flags;
            p.duty = 0;
            p.counter = 0;
            p.high = false;
            p.onTicks = 0;
            canIoConfigure(m.pin, true, DPIN_MOD_NONE, false);
            p.active = true;                    // last: the interrupt starts using it now
            if (m.bit + 1 > this->pwmCount) this->pwmCount = (uint8_t)(m.bit + 1);
            continue;
        }
        if (m.type == MODULE_ANALOG_IN)
        {
            canIoAnalogConfigure(m.pin);
            this->analogPin[m.bit] = m.pin;
            this->analogValue[m.bit] = 0;
            if (m.bit + 1 > this->analogCount) this->analogCount = (uint8_t)(m.bit + 1);
            continue;
        }
        if (m.type == MODULE_STEPGEN)
        {
            canIoConfigure(m.pin, true, DPIN_MOD_NONE, false);
            canIoConfigure(m.dirPin, true, DPIN_MOD_NONE, false);
            if (m.enablePin != CAN_PIN_NONE) canIoConfigure(m.enablePin, true, DPIN_MOD_NONE, true);

            canNodeJoint_t& j = this->joints[m.bit];
            j.stepPin = m.pin;
            j.dirPin = m.dirPin;
            j.enablePin = m.enablePin;
            j.enabled = false;
            j.addValue = 0;
            j.accumulator = 0;
            j.count = 0;
            j.stepHigh = false;
            j.forward = false;
            j.active = true;                    // last: the interrupt starts using it now
            if (m.bit + 1 > this->jointCount) this->jointCount = (uint8_t)(m.bit + 1);
            continue;
        }
        if (m.type == MODULE_POS_MOTOR)
        {
            bool enHigh = (m.flags & POS_FLAG_EN_HIGH) != 0;
            canIoConfigure(m.pin, true, DPIN_MOD_NONE, false);
            canIoConfigure(m.dirPin, true, DPIN_MOD_NONE, false);
            if (m.enablePin != CAN_PIN_NONE) canIoConfigure(m.enablePin, true, DPIN_MOD_NONE, !enHigh);

            canNodePosMotor_t& pm = this->posMotors[m.bit];
            pm.stepPin = m.pin;
            pm.dirPin = m.dirPin;
            pm.enablePin = m.enablePin;
            pm.dirInvert = (m.flags & POS_FLAG_DIR_INV) != 0;
            pm.enableHigh = enHigh;
            pm.enabled = false;
            pm.moving = false;
            pm.onInput = false;
            pm.stopInputBit = POS_STOP_IN_NONE;
            pm.stopLevel = true;
            pm.targetSteps = 0;
            pm.count = 0;
            pm.curSpeed = 0.0f;
            pm.maxSpeed = 0.0f;
            pm.accel = 0.0f;
            pm.addValue = 0;
            pm.accumulator = 0;
            pm.stepHigh = false;
            pm.forward = false;
            pm.lastStatus = this->now;
            pm.statusDirty = true;
            pm.active = true;                   // last: the interrupt starts using it now
            if (m.bit + 1 > this->posMotorCount) this->posMotorCount = (uint8_t)(m.bit + 1);
            continue;
        }
        if (m.type == MODULE_TMC2209)
        {
            // UART line idle high, the pull up holds it while the driver answers
            canIoConfigure(m.pin, true, DPIN_MOD_PULLUP, true);
            int k = this->tmcCount;
            this->tmc[k].setup(m.pin, m.flags & TMC_ADDR_MASK, m.dirPin, (uint16_t)(m.bit * 10),
                               (uint16_t)(1u << (m.flags >> TMC_MSTEP_SHIFT)), (m.flags & TMC_STEALTH) != 0, m.enablePin);
            this->tmc[k].start();
            this->tmcModule[k] = (uint8_t)i;
            this->lastEmcy[k] = this->now;
            this->tmcCount = (uint8_t)(k + 1);      // last: the interrupt ticks it from now on
            continue;
        }
        bool output = (m.flags & DPIN_OUTPUT) != 0;
        canIoConfigure(m.pin, output, (m.flags & DPIN_MOD_MASK) >> DPIN_MOD_SHIFT, (m.flags & DPIN_SAFE_HIGH) != 0);
    }

    // the LED chains, once all their segments are known (the length); off until LinuxCNC is there
    for (int c = 0; c < this->rgbChainCount; c++)
    {
        canNodeRgbChain_t& chain = this->rgbChain[c];
        if (!canIoRgbConfigure(chain.pin, chain.leds, rgbBytesPerLed(chain.order)))
        {
            char name[6];
            printf("RGB: no timer / DMA for the chain on %s\n", canPinName(chain.pin, name));
            chain.leds = 0;                     // never sent
        }
    }
    this->rgbSafe = true;
    this->rgbFrames = 0;

    this->state = NODE_STATE_RUNNING;
    this->lastCommand = this->now;
    this->lastJoint = this->now;
    this->lastPosTick = this->now;
    this->jointsStopped = false;
    this->commandCount = 0;
    this->jointFrames = 0;
    this->pwmFrames = 0;
    this->writePwm();                           // safe duty until LinuxCNC is there
    memset(this->analogSum, 0, sizeof(this->analogSum));
    this->analogSamples = 0;
    this->lastAnalogSample = this->now;
    this->lastAnalog = this->now;
    this->sendStatus(this->readInputs());
}


void CanNode::releaseModules()
{
    // outputs to their safe level and drivers disabled first, then all pins back to high impedance
    this->setSafe(true);
    this->writeOutputs();
    this->stopJoints();
    this->stopPosMotors();
    for (int i = 0; i < CAN_NODE_JOINTS; i++) this->joints[i].active = false;
    this->jointCount = 0;
    for (int i = 0; i < CAN_NODE_POS_MOTORS; i++) this->posMotors[i].active = false;
    this->posMotorCount = 0;
    for (int i = 0; i < this->tmcCount; i++) this->tmc[i].stop();
    this->tmcCount = 0;
    this->analogCount = 0;
    for (int i = 0; i < CAN_NODE_PWM; i++)
    {
        bool was = this->pwm[i].active;
        this->pwm[i].active = false;            // first: the interrupt leaves the pin alone
        if (was) canIoWrite(this->pwm[i].pin, false);
    }
    this->pwmCount = 0;
    for (int c = 0; c < this->rgbChainCount; c++) canIoRgbRelease(this->rgbChain[c].pin);
    this->rgbChainCount = 0;
    this->rgbCount = 0;
    this->accel.stop();
    this->impactOn = false;

    uint8_t pins[MODULE_PINS_MAX];
    for (int i = 0; i < this->moduleCount; i++)
    {
        int n = modulePins(this->modules[i], pins);
        for (int k = 0; k < n; k++) canIoRelease(pins[k]);
    }
    this->moduleCount = 0;
}
