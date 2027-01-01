#include "CanNode.h"
#include "canNodeIo.h"

#include <stdio.h>
#include <string.h>
#include <math.h>


CanNode::CanNode(CanBus* can, uint32_t baseFreq) :
    can(can),
    node(0),
    state(NODE_STATE_UNASSIGNED),
    now(0),
    lastHeartbeat(0),
    moduleCount(0),
    pendingCount(0),
    expectedCount(0),
    checksum(0),
    receiving(false),
    outputs(0),
    safe(true),
    safeSince(0),
    safeExpired(false),
    safeTimeout(CAN_SAFE_TIMEOUT_DEFAULT_S),
    inputs(0),
    lastCommand(0),
    lastStatus(0),
    lastStatusTry(0),
    commandCount(0),
    jointCount(0),
    lastJoint(0),
    jointsStopped(false),
    jointFrames(0),
    tmcCount(0),
    analogCount(0),
    analogSamples(0),
    lastAnalogSample(0),
    lastAnalog(0),
    pwmCount(0),
    pwmFrames(0),
    rgbChainCount(0),
    rgbCount(0),
    rgbSafe(true),
    rgbFrames(0),
    accelModule(0),
    lastAccel(0),
    lastAccelEmcy(0),
    accelFrames(0),
    impactOn(false),
    impactModule(0),
    impactBit(0),
    posMotorCount(0),
    lastPosTick(0)
{
    memset(this->joints, 0, sizeof(this->joints));
    memset(this->posMotors, 0, sizeof(this->posMotors));
    memset(this->pwm, 0, sizeof(this->pwm));
    memset(this->rgbChain, 0, sizeof(this->rgbChain));
    memset(this->rgbSeg, 0, sizeof(this->rgbSeg));
    // as the Remora stepgen: no floating point in the interrupt (the Cortex-M0+ has no FPU)
    this->frequencyScale = ((int64_t)1 << (NODE_STEPBIT + 32)) / baseFreq;

    // 96-bit factory unique ID of the STM32 -> 48-bit UUID
    uint32_t w[3];
    canIoUniqueId(w);
    uint8_t uid[12];
    memcpy(uid, w, sizeof(uid));
    canUuidFromUid(uid, this->uuid);
}


void CanNode::sendHeartbeat()
{
    canHeartbeat_t hb;
    hb.state = this->state;
    hb.protocol = CAN_PROTOCOL_VERSION;
    hb.errors = this->can->getErrorCount();
    hb.uptime = this->now;

    canFrame_t f;
    f.id = CAN_ID_HEARTBEAT + this->node;
    f.extended = false;
    f.len = sizeof(hb);
    memcpy(f.data, &hb, sizeof(hb));
    this->can->send(f);
}


void CanNode::sendStatus(uint16_t in)
{
    canStatus_t status = { in };

    canFrame_t f;
    f.id = CAN_ID_STATUS + this->node;
    f.extended = false;
    f.len = sizeof(status);
    memcpy(f.data, &status, sizeof(status));
    if (this->can->send(f))
    {
        this->inputs = in;
        this->lastStatus = this->now;
    }
}


/***********************************************************************
    Process data (phase 3)
************************************************************************/

// duties to high ticks: the commanded one, or the safe duty while the hub or LinuxCNC is gone
void CanNode::writePwm()
{
    for (int i = 0; i < this->pwmCount; i++)
    {
        canNodePwm_t& p = this->pwm[i];
        if (!p.active) continue;
        uint32_t duty = !this->safe ? p.duty
                      : this->safeExpired ? 0 : (uint32_t)p.safeDuty * (CAN_PWM_FULL / 100);
        p.onTicks = (uint16_t)((duty * p.period + CAN_PWM_FULL / 2) / CAN_PWM_FULL);
    }
}


void CanNode::handlePwm(const canFrame_t& frame)
{
    if (!this->pwmCount || frame.len < 2 * this->pwmCount) return;
    if (this->state != NODE_STATE_RUNNING && this->state != NODE_STATE_SAFE) return;

    for (int i = 0; i < this->pwmCount; i++)
    {
        uint16_t duty = (uint16_t)(frame.data[2 * i] | (frame.data[2 * i + 1] << 8));
        this->pwm[i].duty = duty > CAN_PWM_FULL ? CAN_PWM_FULL : duty;
    }
    this->pwmFrames++;
    this->writePwm();
}


void CanNode::handleRgb(const canFrame_t& frame)
{
    if (!this->rgbCount || frame.len < 4) return;
    if (this->state != NODE_STATE_RUNNING && this->state != NODE_STATE_SAFE) return;

    int k = frame.data[0];
    for (int i = 0; i < (frame.len - 1) / 3 && k + i < this->rgbCount; i++)
    {
        canNodeRgbSegment_t& s = this->rgbSeg[k + i];
        uint32_t color = ((uint32_t)frame.data[1 + 3 * i] << 16) | ((uint32_t)frame.data[2 + 3 * i] << 8) |
                         frame.data[3 + 3 * i];
        if (color != s.color)
        {
            s.color = color;
            this->rgbChain[s.chain].dirty = true;
        }
    }
    this->rgbFrames++;
}


// the chains that changed (colour, safe state) and once per CAN_RGB_REFRESH_MS, main loop
void CanNode::serviceRgb()
{
    if (this->safe != this->rgbSafe)
    {
        this->rgbSafe = this->safe;
        for (int c = 0; c < this->rgbChainCount; c++) this->rgbChain[c].dirty = true;
    }

    for (int c = 0; c < this->rgbChainCount; c++)
    {
        canNodeRgbChain_t& chain = this->rgbChain[c];
        if (!chain.leds) continue;
        if (!chain.dirty && (this->now - chain.lastSend) < CAN_RGB_REFRESH_MS) continue;

        int bpl = rgbBytesPerLed(chain.order);
        memset(chain.bytes, 0, chain.leds * bpl);
        if (!this->safe)
        {
            for (int i = 0; i < this->rgbCount; i++)
            {
                const canNodeRgbSegment_t& s = this->rgbSeg[i];
                if (s.chain != c) continue;
                uint8_t b[RGB_MAX_BYTES];
                rgbBytes(s.color, chain.order, b);
                for (int l = s.first; l < s.first + s.count; l++) memcpy(&chain.bytes[bpl * l], b, bpl);
            }
        }
        if (canIoRgbSend(chain.pin, chain.bytes))
        {
            chain.dirty = false;
            chain.lastSend = this->now;
        }
    }
}


void CanNode::writeOutputs()
{
    this->writePwm();
    for (int i = 0; i < this->moduleCount; i++)
    {
        const canNodeModule_t& m = this->modules[i];
        if (m.type != MODULE_DIGITAL_PIN || !(m.flags & DPIN_OUTPUT)) continue;

        bool level;
        if (this->safe && this->safeExpired) level = (m.flags & DPIN_INVERT) != 0;  // off: as LinuxCNC's 0
        else if (this->safe) level = (m.flags & DPIN_SAFE_HIGH) != 0;      // physical level, not inverted
        else level = (((this->outputs >> m.bit) & 1) != 0) != ((m.flags & DPIN_INVERT) != 0);
        canIoWrite(m.pin, level);
    }
}


void CanNode::setSafe(bool safe)
{
    if (safe && !this->safe)
    {
        this->safeSince = this->now;
        this->safeExpired = false;
    }
    if (!safe) this->safeExpired = false;
    this->safe = safe;
}


// a hotend fan must not run for ever without LinuxCNC: after safeTimeout in the safe state every
// output whose safe value is on goes off (as LinuxCNC's 0), until LinuxCNC is back
void CanNode::serviceSafeTimeout()
{
    if (!this->safe || this->safeExpired || !this->safeTimeout) return;
    if ((this->now - this->safeSince) < (uint32_t)this->safeTimeout * 1000u) return;
    this->safeExpired = true;
    this->writeOutputs();
    printf("safe state for %u s: all outputs off\n", (unsigned)this->safeTimeout);
    this->printOutputs("SAFE TIMEOUT");
}


uint16_t CanNode::readInputs()
{
    uint16_t in = 0;
    for (int i = 0; i < this->moduleCount; i++)
    {
        const canNodeModule_t& m = this->modules[i];
        if (m.type != MODULE_DIGITAL_PIN || (m.flags & DPIN_OUTPUT)) continue;
        if (canIoRead(m.pin) != ((m.flags & DPIN_INVERT) != 0)) in |= (uint16_t)(1u << m.bit);
    }
    if (this->impactOn && this->accel.impact(this->now)) in |= (uint16_t)(1u << this->impactBit);
    return in;
}


void CanNode::handleCommand(const canFrame_t& frame)
{
    if (frame.len < 3) return;
    if (this->state != NODE_STATE_RUNNING && this->state != NODE_STATE_SAFE) return;

    canCommand_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    memcpy(&cmd, frame.data, frame.len < sizeof(cmd) ? frame.len : sizeof(cmd));

    bool safe = (cmd.flags & CMD_FLAG_SAFE) != 0;
    bool changed = this->commandCount == 0 || cmd.outputs != this->outputs || safe != this->safe;

    this->lastCommand = this->now;
    this->commandCount++;
    this->outputs = cmd.outputs;
    if (frame.len >= sizeof(canCommand_t)) this->safeTimeout = cmd.safeTimeout;     // older hubs: the default
    this->setSafe(safe);

    if (this->state == NODE_STATE_SAFE)
    {
        this->state = NODE_STATE_RUNNING;
        printf("COMMAND from the hub again, running\n");
    }
    this->writeOutputs();
    if (changed) this->printOutputs("COMMAND");
}


/***********************************************************************
    Joints: step generators, same DDS as the Remora stepgen module
************************************************************************/

void CanNode::setJointEnable(canNodeJoint_t& j, bool enabled)
{
    if (enabled == j.enabled) return;
    j.enabled = enabled;
    if (j.enablePin != CAN_PIN_NONE) canIoWrite(j.enablePin, !enabled);        // active low
}


void CanNode::stopJoints()
{
    for (int i = 0; i < CAN_NODE_JOINTS; i++)
    {
        canNodeJoint_t& j = this->joints[i];
        if (!j.active) continue;
        j.addValue = 0;
        this->setJointEnable(j, false);
    }
}


void CanNode::handleJoint(const canFrame_t& frame)
{
    if (frame.len < 2 || !this->jointCount) return;
    if (this->state != NODE_STATE_RUNNING && this->state != NODE_STATE_SAFE) return;

    uint8_t enable = frame.data[0];
    bool run = this->state == NODE_STATE_RUNNING;       // SAFE: hub gone, drivers stay off

    for (int i = 0; i < this->jointCount; i++)
    {
        canNodeJoint_t& j = this->joints[i];
        if (!j.active) continue;

        bool on = run && ((enable >> i) & 1) && frame.len >= 2 + 3 * (i + 1);
        int32_t freq = on ? canGetInt24(&frame.data[2 + 3 * i]) : 0;

        // scaled here in the main loop, the interrupt only adds
        int64_t add = (int64_t)freq * this->frequencyScale;
        j.addValue = (int32_t)(add >= 0 ? add >> 32 : -((-add) >> 32));       // truncated towards zero
        this->setJointEnable(j, on);
    }

    if (this->jointsStopped)
    {
        this->jointsStopped = false;
        printf("JOINT from the hub again\n");
    }
    this->lastJoint = this->now;
    this->jointFrames++;
    this->sendJointFeedback(frame.data[1]);
}


void CanNode::sendJointFeedback(uint8_t seq)
{
    canFrame_t f;
    f.id = CAN_ID_JOINT_FEEDBACK + this->node;
    f.extended = false;
    f.len = (uint8_t)(2 + 3 * this->jointCount);
    f.data[0] = seq;
    f.data[1] = 0;
    for (int i = 0; i < this->jointCount; i++)
    {
        const canNodeJoint_t& j = this->joints[i];
        if (j.enabled) f.data[1] |= (uint8_t)(1u << i);
        canPutInt24(&f.data[2 + 3 * i], j.count);
    }
    this->can->send(f);                     // a lost one is replaced by the next, every JOINT is answered
}


/***********************************************************************
    TMC2209 drivers
************************************************************************/

bool CanNode::sendTmcStatus(int i)
{
    canFrame_t f;
    f.id = CAN_ID_EMCY + this->node;
    f.extended = false;
    f.len = 4;
    f.data[0] = EMCY_TMC;
    f.data[1] = this->tmcModule[i];
    f.data[2] = this->tmc[i].getStatus();
    f.data[3] = this->tmc[i].getVersion();
    return this->can->send(f);
}


void CanNode::serviceTmc()
{
    char name[6];
    for (int i = 0; i < this->tmcCount; i++)
    {
        NodeTmc2209& t = this->tmc[i];
        bool changed = t.service(this->now);
        if (changed)
        {
            printf("TMC2209 %s: %s", canPinName(t.getPin(), name), tmcStatusText(t.getStatus()));
            if (t.getStatus() == TMC_STATUS_OK) printf(", version 0x%02x", t.getVersion());
            printf("\n");
        }
        // on a change, and regularly: the hub may have missed it
        if ((changed || (this->now - this->lastEmcy[i]) >= CAN_EMCY_REPEAT_MS) && this->sendTmcStatus(i))
        {
            this->lastEmcy[i] = this->now;
        }
    }
}


/***********************************************************************
    Analog inputs
************************************************************************/

void CanNode::serviceAnalog()
{
    if (!this->analogCount) return;

    if ((this->now - this->lastAnalogSample) >= CAN_ANALOG_SAMPLE_MS)
    {
        this->lastAnalogSample = this->now;
        for (int i = 0; i < this->analogCount; i++) this->analogSum[i] += canIoAnalogRead(this->analogPin[i]);
        this->analogSamples++;
    }

    if ((this->now - this->lastAnalog) < CAN_ANALOG_MS || !this->analogSamples) return;

    canFrame_t f;
    f.id = CAN_ID_ANALOG + this->node;
    f.extended = false;
    f.len = (uint8_t)(2 * this->analogCount);
    for (int i = 0; i < this->analogCount; i++)
    {
        uint16_t v = (uint16_t)(this->analogSum[i] / this->analogSamples);
        f.data[2 * i] = (uint8_t)v;
        f.data[2 * i + 1] = (uint8_t)(v >> 8);
    }
    // TX queue full: keep averaging, try again in the next ms
    if (!this->can->send(f)) return;

    for (int i = 0; i < this->analogCount; i++)
    {
        this->analogValue[i] = (uint16_t)(f.data[2 * i] | (f.data[2 * i + 1] << 8));
        this->analogSum[i] = 0;
    }
    this->analogSamples = 0;
    this->lastAnalog = this->now;
}


/***********************************************************************
    Accelerometer
************************************************************************/

bool CanNode::sendAccelStatus()
{
    canFrame_t f;
    f.id = CAN_ID_EMCY + this->node;
    f.extended = false;
    f.len = 4;
    f.data[0] = EMCY_ACCEL;
    f.data[1] = this->accelModule;
    f.data[2] = this->accel.getStatus();
    f.data[3] = this->accel.getDeviceId();
    return this->can->send(f);
}


void CanNode::sendImpact()
{
    uint16_t peak = (uint16_t)lrintf(this->accel.getImpactPeak() * ACCEL_G_PER_COUNT / IMPACT_G_UNIT);
    uint16_t count = (uint16_t)this->accel.getImpactCount();
    canFrame_t f;
    f.id = CAN_ID_EMCY + this->node;
    f.extended = false;
    f.len = 6;
    f.data[0] = EMCY_IMPACT;
    f.data[1] = this->impactModule;
    f.data[2] = (uint8_t)peak;
    f.data[3] = (uint8_t)(peak >> 8);
    f.data[4] = (uint8_t)count;
    f.data[5] = (uint8_t)(count >> 8);
    this->can->send(f);                     // the input bit is what counts, this is for the console
}


void CanNode::serviceAccel()
{
    if (!this->accel.isActive()) return;

    bool changed = this->accel.service(this->now);
    if (changed)
    {
        printf("ADXL345: %s, device ID 0x%02x\n", accelStatusText(this->accel.getStatus()), this->accel.getDeviceId());
    }
    if ((changed || (this->now - this->lastAccelEmcy) >= CAN_EMCY_REPEAT_MS) && this->sendAccelStatus())
    {
        this->lastAccelEmcy = this->now;
    }

    if (this->impactOn && this->accel.takeImpact())
    {
        this->sendImpact();                 // the input bit goes out in STATUS right after this
        printf("IMPACT %d, %d mg\n", (int)this->accel.getImpactCount(),
               (int)(this->accel.getImpactPeak() * ACCEL_G_PER_COUNT * 1000.0f));
    }

    // the average of the new samples, every CAN_ACCEL_MS; nothing new (low rate): no frame
    if ((this->now - this->lastAccel) < CAN_ACCEL_MS) return;
    int16_t xyz[3];
    uint16_t peak;
    uint8_t flags;
    if (!this->accel.take(xyz, &peak, &flags)) return;
    uint32_t peakUnits = (uint32_t)lrintf(peak * ACCEL_G_PER_COUNT / IMPACT_G_UNIT);
    this->lastAccel = this->now;

    canFrame_t f;
    f.id = CAN_ID_ACCEL + this->node;
    f.extended = false;
    f.len = 8;
    for (int a = 0; a < 3; a++)
    {
        f.data[2 * a] = (uint8_t)xyz[a];
        f.data[2 * a + 1] = (uint8_t)((uint16_t)xyz[a] >> 8);
    }
    f.data[6] = (uint8_t)(peakUnits > 255 ? 255 : peakUnits);
    f.data[7] = flags;
    if (this->can->send(f)) this->accelFrames++;      // TX queue full: this one is lost, the next follows in a ms
}


void CanNode::baseTick()
{
    for (int i = 0; i < this->tmcCount; i++) this->tmc[i].tick();

    // PWM: high from the period start for onTicks, written on the edges only
    // (every loop here runs over the configured slots only: 40000 times a second)
    for (int i = 0; i < this->pwmCount; i++)
    {
        canNodePwm_t& p = this->pwm[i];
        if (!p.active) continue;
        if (++p.counter >= p.period) p.counter = 0;
        bool high = p.counter < p.onTicks;
        if (high != p.high)
        {
            canIoWrite(p.pin, high);
            p.high = high;
        }
    }

    for (int i = 0; i < this->jointCount; i++)
    {
        canNodeJoint_t& j = this->joints[i];
        if (!j.active) continue;

        // the step pulse lasts one base period
        if (j.stepHigh)
        {
            canIoWrite(j.stepPin, false);
            j.stepHigh = false;
        }

        int32_t add = j.addValue;
        if (add == 0) continue;

        uint32_t before = j.accumulator;
        j.accumulator += (uint32_t)add;
        if (!((before ^ j.accumulator) & (1u << NODE_STEPBIT))) continue;

        bool forward = add > 0;
        if (forward != j.forward)
        {
            canIoWrite(j.dirPin, forward);
            j.forward = forward;
        }
        canIoWrite(j.stepPin, true);
        j.stepHigh = true;
        j.count = forward ? j.count + 1 : j.count - 1;
    }

    for (int i = 0; i < this->posMotorCount; i++)
    {
        canNodePosMotor_t& pm = this->posMotors[i];
        if (!pm.active) continue;

        if (pm.stepHigh)
        {
            canIoWrite(pm.stepPin, false);
            pm.stepHigh = false;
        }

        int32_t add = pm.addValue;
        if (add == 0) continue;

        int32_t rem = pm.targetSteps - pm.count;
        if (rem == 0)
        {
            pm.addValue = 0;
            pm.moving = false;
            continue;
        }

        uint32_t before = pm.accumulator;
        pm.accumulator += (uint32_t)add;
        if (!((before ^ pm.accumulator) & (1u << NODE_STEPBIT))) continue;

        bool forward = add > 0;
        bool dirLevel = pm.dirInvert ? !forward : forward;
        if (dirLevel != pm.forward)
        {
            canIoWrite(pm.dirPin, dirLevel);
            pm.forward = dirLevel;
        }
        canIoWrite(pm.stepPin, true);
        pm.stepHigh = true;
        int32_t nextCount = forward ? pm.count + 1 : pm.count - 1;
        pm.count = nextCount;
        if (nextCount == pm.targetSteps)
        {
            pm.addValue = 0;
            pm.moving = false;
        }
    }
}


void CanNode::setPosMotorEnable(canNodePosMotor_t& pm, bool enabled)
{
    if (pm.enablePin != CAN_PIN_NONE)
    {
        canIoWrite(pm.enablePin, pm.enableHigh ? enabled : !enabled);
    }
    pm.enabled = enabled;
}


void CanNode::stopPosMotors()
{
    for (int i = 0; i < this->posMotorCount; i++)
    {
        canNodePosMotor_t& pm = this->posMotors[i];
        if (!pm.active) continue;
        pm.addValue = 0;
        pm.curSpeed = 0.0f;
        pm.targetSteps = pm.count;
        pm.moving = false;
        pm.stopInputBit = POS_STOP_IN_NONE;
        this->setPosMotorEnable(pm, false);
        pm.statusDirty = true;
    }
}


void CanNode::sendPosStatus(int i)
{
    canNodePosMotor_t& pm = this->posMotors[i];
    canFrame_t f;
    f.id = CAN_ID_POS_STATUS + this->node;
    f.extended = false;
    f.len = 8;
    uint8_t flags = (uint8_t)(i & 0x07u);
    if (pm.moving) flags |= POS_ST_MOVING;
    if (pm.onInput) flags |= POS_ST_ON_INPUT;
    if (pm.enabled) flags |= POS_ST_ENABLED;
    f.data[0] = flags;
    int32_t pos = pm.count;
    memcpy(&f.data[1], &pos, 4);
    uint16_t spd = (uint16_t)(fabsf(pm.curSpeed) / 10.0f);
    f.data[5] = (uint8_t)(spd & 0xFFu);
    f.data[6] = (uint8_t)((spd >> 8) & 0xFFu);
    f.data[7] = 0;
    if (this->can->send(f))
    {
        pm.lastStatus = this->now;
        pm.statusDirty = false;
    }
}


void CanNode::handlePosCmd(const canFrame_t& frame)
{
    if (frame.len < 2 || this->state != NODE_STATE_RUNNING) return;
    uint8_t idx = frame.data[0] & 0x07u;
    uint8_t cmd = (frame.data[0] >> 4) & 0x0Fu;
    if (idx >= this->posMotorCount || !this->posMotors[idx].active) return;

    canNodePosMotor_t& pm = this->posMotors[idx];
    if (cmd == POS_CMD_TARGET && frame.len == 8)
    {
        if (this->safe) return;
        int32_t target = 0;
        memcpy(&target, &frame.data[1], 4);
        uint16_t spd10 = (uint16_t)(frame.data[5] | ((uint16_t)frame.data[6] << 8));
        uint8_t accCode = frame.data[7];

        // Level-triggered stop input: if already triggered at start, finish immediately.
        if (pm.stopInputBit < 16)
        {
            uint16_t in = this->readInputs();
            bool level = ((in >> pm.stopInputBit) & 1u) != 0;
            if (level == pm.stopLevel)
            {
                pm.addValue = 0;
                pm.curSpeed = 0.0f;
                pm.targetSteps = pm.count;
                pm.moving = false;
                pm.onInput = true;
                pm.statusDirty = true;
                this->sendPosStatus(idx);
                return;
            }
        }

        pm.onInput = false;
        pm.maxSpeed = (float)spd10 * 10.0f;
        pm.accel = (float)accCode * 200.0f;
        pm.targetSteps = target;
        if (pm.targetSteps != pm.count && pm.maxSpeed > 0.0f)
        {
            this->setPosMotorEnable(pm, true);
            if (!pm.moving) pm.curSpeed = 0.0f;     // standing: no speed left over from the last move
            pm.moving = true;
        }
        else
        {
            pm.addValue = 0;
            pm.curSpeed = 0.0f;
            pm.moving = false;
        }
        pm.statusDirty = true;
    }
    else if (cmd == POS_CMD_STOP)
    {
        bool hard = (frame.data[1] & 0x01u) != 0;
        if (hard || pm.accel <= 0.0f)
        {
            pm.addValue = 0;
            pm.curSpeed = 0.0f;
            pm.targetSteps = pm.count;
            pm.moving = false;
        }
        else
        {
            // Decelerate to stop within stopping distance
            float dstop = (pm.curSpeed * pm.curSpeed) / (2.0f * pm.accel);
            int32_t stopSteps = (int32_t)(dstop + 0.5f);
            pm.targetSteps = pm.count + (pm.curSpeed >= 0.0f ? stopSteps : -stopSteps);
        }
        pm.stopInputBit = POS_STOP_IN_NONE;
        pm.statusDirty = true;
    }
    else if (cmd == POS_CMD_SET_STOP_IN && frame.len >= 3)
    {
        pm.stopInputBit = frame.data[1];
        pm.stopLevel = frame.data[2] != 0;
    }
    else if (cmd == POS_CMD_ZERO)
    {
        if (!pm.moving)
        {
            pm.count = 0;
            pm.targetSteps = 0;
            pm.statusDirty = true;
        }
    }
}


void CanNode::servicePosMotors()
{
    if (this->posMotorCount == 0) return;

    uint32_t dtMs = this->now - this->lastPosTick;
    if (dtMs == 0) return;
    this->lastPosTick = this->now;
    float dt = (float)dtMs * 0.001f;
    if (dt > 0.05f) dt = 0.05f;

    uint16_t in = this->readInputs();

    for (int i = 0; i < this->posMotorCount; i++)
    {
        canNodePosMotor_t& pm = this->posMotors[i];
        if (!pm.active) continue;

        if (this->safe)
        {
            if (pm.moving || pm.addValue != 0 || pm.enabled)
            {
                pm.addValue = 0;
                pm.curSpeed = 0.0f;
                pm.targetSteps = pm.count;
                pm.moving = false;
                this->setPosMotorEnable(pm, false);
                pm.statusDirty = true;
            }
        }
        else if (pm.moving)
        {
            // Check local level-triggered stop input
            if (pm.stopInputBit < 16)
            {
                bool level = ((in >> pm.stopInputBit) & 1u) != 0;
                if (level == pm.stopLevel)
                {
                    pm.addValue = 0;
                    pm.curSpeed = 0.0f;
                    pm.targetSteps = pm.count;
                    pm.moving = false;
                    pm.onInput = true;
                    pm.statusDirty = true;
                }
            }

            if (pm.moving)
            {
                int32_t rem = pm.targetSteps - pm.count;
                if (rem == 0)
                {
                    pm.addValue = 0;
                    pm.curSpeed = 0.0f;
                    pm.moving = false;
                    pm.statusDirty = true;
                }
                else
                {
                    float dir = (rem > 0) ? 1.0f : -1.0f;
                    float dist = fabsf((float)rem);
                    float desired = pm.maxSpeed;
                    if (pm.accel > 0.0f)
                    {
                        float vBrake = sqrtf(2.0f * pm.accel * dist);
                        if (vBrake < desired) desired = vBrake;
                        if (desired < 50.0f) desired = 50.0f;   // minimum crawl speed to finish last step
                        float targetVel = dir * desired;
                        float dv = pm.accel * dt;
                        if (pm.curSpeed < targetVel - dv) pm.curSpeed += dv;
                        else if (pm.curSpeed > targetVel + dv) pm.curSpeed -= dv;
                        else pm.curSpeed = targetVel;
                    }
                    else
                    {
                        pm.curSpeed = dir * desired;
                    }
                    int32_t add = (int32_t)(((int64_t)(pm.curSpeed) * this->frequencyScale) >> 32);
                    if (add == 0) add = (rem > 0) ? 1 : -1;
                    pm.addValue = add;
                }
            }
        }
        else if (pm.addValue != 0)
        {
            pm.addValue = 0;
            pm.curSpeed = 0.0f;
            pm.statusDirty = true;
        }

        uint32_t period = pm.moving ? CAN_POS_STATUS_MOVE_MS : CAN_POS_STATUS_IDLE_MS;
        if (pm.statusDirty || (this->now - pm.lastStatus) >= period)
        {
            this->sendPosStatus(i);
        }
    }
}


void CanNode::printOutputs(const char* why)
{
    printf("%s: outputs 0x%04x, %s", why, this->outputs,
           this->safe ? "safe (LinuxCNC not connected)" : "LinuxCNC connected");
    char name[6];
    for (int i = 0; i < this->moduleCount; i++)
    {
        const canNodeModule_t& m = this->modules[i];
        if (m.type != MODULE_DIGITAL_PIN || !(m.flags & DPIN_OUTPUT)) continue;
        printf(", %s %s", canPinName(m.pin, name), canIoRead(m.pin) ? "high" : "low");    // read back from the pin
    }
    printf("\n");
}


void CanNode::service(uint32_t now)
{
    this->now = now;
    this->can->service();

    canFrame_t f;
    int budget = 16;
    while (budget-- && this->can->receive(f))
    {
        if (f.extended) continue;
        if (f.id == CAN_ID_LSS) this->handleLss(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_CONFIG + this->node)) this->handleConfig(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_COMMAND + this->node)) this->handleCommand(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_JOINT + this->node)) this->handleJoint(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_POS_CMD + this->node)) this->handlePosCmd(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_PWM + this->node)) this->handlePwm(f);
        else if (this->node && f.id == (uint32_t)(CAN_ID_RGB + this->node)) this->handleRgb(f);
    }

    if (this->state == NODE_STATE_RUNNING || this->state == NODE_STATE_SAFE)
    {
        // hub gone: outputs to their safe state until COMMAND comes back
        if (this->state == NODE_STATE_RUNNING && (now - this->lastCommand) > CAN_COMMAND_TIMEOUT_MS)
        {
            this->state = NODE_STATE_SAFE;
            this->setSafe(true);
            this->writeOutputs();
            this->stopJoints();
            this->stopPosMotors();
            printf("no COMMAND from the hub, outputs in their safe state\n");
            this->printOutputs("SAFE");
        }

        // JOINT comes every servo period: without it the motion stops right away, drivers disabled
        if (this->jointCount && !this->jointsStopped && (now - this->lastJoint) > CAN_JOINT_TIMEOUT_MS)
        {
            this->jointsStopped = true;
            this->stopJoints();
            printf("no JOINT from the hub, joints stopped, drivers disabled\n");
        }

        this->serviceSafeTimeout();
        this->servicePosMotors();
        this->serviceTmc();
        this->serviceAnalog();
        this->serviceRgb();
        this->serviceAccel();

        // TX queue full (nobody acknowledges): try again in the next ms, not on every loop pass
        uint16_t in = this->readInputs();
        if ((in != this->inputs || (now - this->lastStatus) >= CAN_PROCESS_MS) && now != this->lastStatusTry)
        {
            this->lastStatusTry = now;
            this->sendStatus(in);
        }
    }

    if (this->node && (now - this->lastHeartbeat) >= CAN_HEARTBEAT_MS)
    {
        this->lastHeartbeat = now;
        this->sendHeartbeat();
    }
}
