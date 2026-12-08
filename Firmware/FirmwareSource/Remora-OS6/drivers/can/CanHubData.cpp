#include "CanHub.h"
#include "NodeTmc2209.h"
#include "drivers/rgb/rgbColor.h"

#include <stdio.h>
#include <string.h>
#include <math.h>


// the local Temperature module's formula (sensors/thermistor): ADC 0 ... 65535 over the pullup
static float thermistorTemperature(uint16_t adc, float beta, float r0, float t0, float pullup)
{
    if (adc == 0 || adc == 0xFFFF) return CAN_TEMP_ERROR;                      // shorted / open
    float r = pullup / ((65536.0f / adc) - 1.0f);
    float t = (1.0f / ((1.0f / (t0 + 273.15f)) + (logf(r / r0) / beta))) - 273.15f;
    return t > 0.0f ? t : CAN_TEMP_ERROR;                                       // as the local module: <= 0 is an error
}


void CanHub::handleAnalog(const canFrame_t& frame)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_ANALOG));
    if (!n || n->cfgState != CFG_STATE_DONE || frame.len < 2 * n->analogCount) return;

    for (int i = 0; i < n->analogCount; i++)
    {
        uint16_t raw = (uint16_t)(frame.data[2 * i] | (frame.data[2 * i + 1] << 8));
        n->analogRaw[i] = raw;
        // here, a few times a second: logf costs the Cortex-M0+ (no FPU) too much for every loop pass
        n->temperature[i] = thermistorTemperature(raw, n->thermBeta[i], n->thermR0[i], n->thermT0[i], n->thermPullup[i]);
    }
    n->analogValid = true;
}


void CanHub::writeVariables(volatile float* pv)
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        const canNodeEntry_t* n = &this->nodes[i];
        bool ok = n->alive && n->cfgState == CFG_STATE_DONE && n->analogValid;
        for (int k = 0; k < n->analogCount; k++) pv[n->analogPv[k]] = ok ? n->temperature[k] : CAN_TEMP_ERROR;

        if (!n->hasAccel) continue;
        ok = n->alive && n->cfgState == CFG_STATE_DONE && n->accelValid && n->accelStatus == ACCEL_STATUS_OK;
        for (int a = 0; a < 3; a++) if (n->accelPv[a] >= 0) pv[n->accelPv[a]] = ok ? n->accel[a] : 0.0f;
        if (n->hasImpact && n->impactPeakPv >= 0) pv[n->impactPeakPv] = ok ? n->impactPeak : 0.0f;
    }
}


uint16_t CanHub::getImpactCount(int node)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    return (n && n->hasImpact) ? n->impactCount : 0;
}


void CanHub::handleAccel(const canFrame_t& frame)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_ACCEL));
    if (!n || !n->hasAccel || n->cfgState != CFG_STATE_DONE || frame.len < 8) return;

    int16_t raw[3];
    for (int a = 0; a < 3; a++) raw[a] = (int16_t)(frame.data[2 * a] | (frame.data[2 * a + 1] << 8));
    static const float scale = ACCEL_G_PER_COUNT * 9806.65f;     // counts -> mm/s^2
    for (int a = 0; a < 3; a++) n->accel[a] = (float)(raw[n->accelAxis[a]] * n->accelSign[a]) * scale;
    n->impactPeak = frame.data[6] * IMPACT_G_UNIT;
    n->accelValid = true;
    n->accelFrames++;
    if (frame.data[7] & ACCEL_FRAME_OVERRUN) n->accelOverruns++;
}


bool CanHub::getAccel(int node, float xyz[3])
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    if (!n || !n->hasAccel || !n->accelValid) return false;
    for (int a = 0; a < 3; a++) xyz[a] = n->accel[a];
    return true;
}


void CanHub::sendPwm(canNodeEntry_t* n, const volatile float* setPoint, uint32_t now)
{
    uint16_t duty[CAN_NODE_PWM];
    bool changed = !n->pwmSent;
    for (int i = 0; i < n->pwmCount; i++)
    {
        // as the local PWM module: SP in %, limited to 0 ... 100 (a PID may go negative), scaled by PWM Max
        float sp = setPoint[n->pwmSp[i]];
        if (!(sp > 0.0f)) sp = 0.0f;
        if (sp > 100.0f) sp = 100.0f;
        duty[i] = (uint16_t)(sp * (CAN_PWM_FULL / 100) * n->pwmMax[i] / 255.0f + 0.5f);
        if (duty[i] != n->pwmDuty[i]) changed = true;
    }

    // on a change, but not more often than CAN_PWM_MIN_MS (a PID changes it every servo period)
    uint32_t since = now - n->lastPwm;
    if (!(changed && since >= CAN_PWM_MIN_MS) && since < CAN_PWM_REFRESH_MS) return;

    canFrame_t f;
    f.id = CAN_ID_PWM + n->node;
    f.extended = false;
    f.len = (uint8_t)(2 * n->pwmCount);
    for (int i = 0; i < n->pwmCount; i++)
    {
        f.data[2 * i] = (uint8_t)duty[i];
        f.data[2 * i + 1] = (uint8_t)(duty[i] >> 8);
    }
    if (!this->can->send(f)) return;        // TX queue full: next loop pass
    for (int i = 0; i < n->pwmCount; i++) n->pwmDuty[i] = duty[i];
    n->lastPwm = now;
    n->pwmSent = true;
}


void CanHub::servicePwm(uint32_t now, const volatile float* setPoint)
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (n->pwmCount && n->alive && n->cfgState == CFG_STATE_DONE) this->sendPwm(n, setPoint, now);
    }
}


void CanHub::sendRgb(canNodeEntry_t* n, const volatile float* setPoint, uint32_t now)
{
    uint32_t color[CAN_NODE_RGB];
    bool changed = !n->rgbSent;
    for (int i = 0; i < n->rgbCount; i++)
    {
        color[i] = rgbFromSetPoint(setPoint[n->rgbSp[i]]);
        if (color[i] != n->rgbColor[i]) changed = true;
    }

    uint32_t since = now - n->lastRgb;
    if (!(changed && since >= CAN_RGB_MIN_MS) && since < CAN_RGB_REFRESH_MS) return;

    for (int k = 0; k < n->rgbCount; k += CAN_RGB_PER_FRAME)
    {
        canFrame_t f;
        f.id = CAN_ID_RGB + n->node;
        f.extended = false;
        f.data[0] = (uint8_t)k;
        int segs = n->rgbCount - k < CAN_RGB_PER_FRAME ? n->rgbCount - k : CAN_RGB_PER_FRAME;
        for (int i = 0; i < segs; i++)
        {
            f.data[1 + 3 * i] = (uint8_t)(color[k + i] >> 16);
            f.data[2 + 3 * i] = (uint8_t)(color[k + i] >> 8);
            f.data[3 + 3 * i] = (uint8_t)color[k + i];
        }
        f.len = (uint8_t)(1 + 3 * segs);
        if (!this->can->send(f)) return;    // TX queue full: all of them again in the next loop pass
    }
    for (int i = 0; i < n->rgbCount; i++) n->rgbColor[i] = color[i];
    n->lastRgb = now;
    n->rgbSent = true;
}


void CanHub::serviceRgb(uint32_t now, const volatile float* setPoint)
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (n->rgbCount && n->alive && n->cfgState == CFG_STATE_DONE) this->sendRgb(n, setPoint, now);
    }
}


uint8_t CanHub::getTmcStatus(int node, int driver)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    if (!n) return TMC_STATUS_NONE;
    for (int i = 0; i < n->moduleCount; i++)
    {
        if (n->modules[i][0] == MODULE_TMC2209 && driver-- == 0) return n->tmcStatus[i];
    }
    return TMC_STATUS_NONE;
}


void CanHub::handleEmcy(const canFrame_t& frame)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_EMCY));
    if (!n || frame.len < 4) return;

    uint8_t i = frame.data[1];
    if (frame.data[0] == EMCY_IMPACT)
    {
        if (!n->hasImpact || i != n->impactModule || frame.len < 6) return;
        n->impactLastPeak = (uint16_t)(frame.data[2] | (frame.data[3] << 8)) * IMPACT_G_UNIT;
        n->impactCount = (uint16_t)(frame.data[4] | (frame.data[5] << 8));
        n->impactReport = true;
        return;
    }
    if (frame.data[0] == EMCY_ACCEL)
    {
        if (!n->hasAccel || i != n->accelModule) return;
        if (n->accelStatus != frame.data[2]) n->accelReport = true;
        n->accelStatus = frame.data[2];
        n->accelId = frame.data[3];
        return;
    }
    if (frame.data[0] != EMCY_TMC) return;
    if (i >= n->moduleCount || n->modules[i][0] != MODULE_TMC2209) return;
    if (n->tmcStatus[i] != frame.data[2]) n->tmcReport |= (uint16_t)(1u << i);
    n->tmcStatus[i] = frame.data[2];
    n->tmcVersion[i] = frame.data[3];
}


/***********************************************************************
    Process data (phase 3)
************************************************************************/

void CanHub::sendCommand(canNodeEntry_t* n, uint16_t outputs, bool safe, uint32_t now)
{
    canCommand_t cmd;
    cmd.outputs = 0;
    for (int i = 0; i < n->outCount; i++)
    {
        if (outputs & (1u << n->outBit[i])) cmd.outputs |= (uint16_t)(1u << i);
    }
    cmd.flags = safe ? CMD_FLAG_SAFE : 0;
    cmd.reserved = 0;
    cmd.safeTimeout = n->safeTimeout;

    // on a change, and regularly: the node goes to its safe state without COMMAND
    if (cmd.outputs == n->lastOutputs && cmd.flags == n->lastFlags && (now - n->lastCommand) < CAN_PROCESS_MS) return;

    canFrame_t f;
    f.id = CAN_ID_COMMAND + n->node;
    f.extended = false;
    f.len = sizeof(cmd);
    memcpy(f.data, &cmd, sizeof(cmd));
    if (this->can->send(f))
    {
        // output changes only, and not while LinuxCNC runs: a line costs ~8 ms of main loop,
        // the SPI frames get lost and the link drops (the node prints every change itself)
        if (!this->quiet && (cmd.outputs != n->lastOutputs || !n->commandSent))
        {
            printf("CAN: node %d COMMAND outputs 0x%04x (LinuxCNC outputs 0x%04x), %s\n", n->node, cmd.outputs,
                   outputs, safe ? "safe (LinuxCNC not connected)" : "LinuxCNC connected");
        }
        n->commandSent = true;
        n->lastOutputs = cmd.outputs;
        n->lastFlags = cmd.flags;
        n->lastCommand = now;
    }
}


void CanHub::handleStatus(const canFrame_t& frame)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_STATUS));
    if (!n || n->cfgState != CFG_STATE_DONE || frame.len < sizeof(canStatus_t)) return;

    canStatus_t s;
    memcpy(&s, frame.data, sizeof(s));

    uint16_t values = 0;
    for (int i = 0; i < n->inCount; i++)
    {
        if (s.inputs & (1u << i)) values |= (uint16_t)(1u << n->inBit[i]);
    }
    n->inValues = values;
}


/***********************************************************************
    Joints: JOINT after every LinuxCNC WRITE, JOINT FEEDBACK back
************************************************************************/

bool CanHub::sendJoint(canNodeEntry_t* n, const volatile int32_t* freq, uint8_t enable, bool safe)
{
    canFrame_t f;
    f.id = CAN_ID_JOINT + n->node;
    f.extended = false;
    f.len = (uint8_t)(2 + 3 * n->jointCount);
    f.data[0] = 0;
    f.data[1] = (uint8_t)(n->jointSeq + 1);
    for (int i = 0; i < n->jointCount; i++)
    {
        int joint = n->jointNum[i];
        int32_t v = safe ? 0 : freq[joint];
        if (v > CAN_FREQ_MAX) v = CAN_FREQ_MAX;
        else if (v < -CAN_FREQ_MAX) v = -CAN_FREQ_MAX;
        if (!safe && ((enable >> joint) & 1)) f.data[0] |= (uint8_t)(1u << i);
        canPutInt24(&f.data[2 + 3 * i], v);
    }
    if (!this->can->send(f)) return false;
    n->jointSeq++;
    return true;
}


void CanHub::handleJointFeedback(const canFrame_t& frame)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_JOINT_FEEDBACK));
    if (!n || n->cfgState != CFG_STATE_DONE || frame.len < 2 + 3 * n->jointCount) return;

    for (int i = 0; i < n->jointCount; i++)
    {
        uint32_t raw = canGetUint24(&frame.data[2 + 3 * i]);
        n->jointPos[i] += canDelta24(raw, n->jointRaw[i]);
        n->jointRaw[i] = raw;
    }
    n->jointFeedbacks++;
}


void CanHub::serviceJoints(uint32_t now, bool fresh, bool safe, const volatile int32_t* freq, uint8_t enable,
                           volatile int32_t* feedback)
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (!n->jointCount) continue;

        // the last position stays while the node is lost: LinuxCNC sees a following error
        for (int k = 0; k < n->jointCount; k++) feedback[n->jointNum[k]] = n->jointPos[k];

        if (!n->alive || n->cfgState != CFG_STATE_DONE) continue;

        // right after a WRITE frame; without LinuxCNC regularly, the node stops without JOINT
        if (fresh) n->jointPending = true;
        if (!n->jointPending && (now - n->lastJoint) < CAN_JOINT_REFRESH_MS) continue;

        if (this->sendJoint(n, freq, enable, safe))
        {
            n->jointPending = false;
            n->lastJoint = now;
        }
    }
}


uint8_t CanHub::jointMask()
{
    return this->usedJoints;
}


uint16_t CanHub::inputMask()
{
    uint16_t mask = 0;
    for (int i = 0; i < this->nodeCount; i++) mask |= this->nodes[i].inMask;
    if (this->statusBit >= 0) mask |= (uint16_t)(1u << this->statusBit);
    return mask;
}


uint16_t CanHub::inputValues()
{
    uint16_t values = 0;
    for (int i = 0; i < this->nodeCount; i++)
    {
        const canNodeEntry_t* n = &this->nodes[i];
        values |= (n->alive && n->cfgState == CFG_STATE_DONE) ? n->inValues : n->inLost;
    }
    if (this->statusBit >= 0 && this->networkOk()) values |= (uint16_t)(1u << this->statusBit);
    return values;
}
