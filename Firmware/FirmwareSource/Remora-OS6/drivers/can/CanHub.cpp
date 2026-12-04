#include "CanHub.h"
#include "NodeTmc2209.h"

#include <stdio.h>
#include <string.h>


static int hexDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

bool canParseUuid(const char* text, uint8_t uuid[6])
{
    if (!text || strlen(text) != 12) return false;
    for (int i = 0; i < 6; i++)
    {
        int hi = hexDigit(text[2 * i]), lo = hexDigit(text[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        uuid[i] = (uint8_t)(hi << 4 | lo);
    }
    return true;
}


CanHub::CanHub(CanBus* can) :
    can(can),
    nodeCount(0),
    lastIdentify(0),
    quiet(false),
    bootStart(0),
    started(false),
    bootReported(false),
    statusBit(-1),
    unknownNew(false),
    usedOutputs(0),
    usedInputs(0),
    usedJoints(0),
    usedVariables(0),
    usedSetPoints(0)
{
    memset(this->nodes, 0, sizeof(this->nodes));
    memset(this->unknown, 0, sizeof(this->unknown));
}


bool CanHub::addNode(const char* uuidHex, int node, const char* comment, bool mandatory)
{
    if (this->nodeCount >= CAN_NODE_MAX) return false;

    canNodeEntry_t* n = &this->nodes[this->nodeCount];
    if (!canParseUuid(uuidHex, n->uuid))
    {
        printf("CAN: invalid UUID '%s', expected 12 hex digits\n", uuidHex ? uuidHex : "");
        return false;
    }
    if (node < 1 || node > CAN_NODE_MAX)
    {
        printf("CAN: invalid node number %d, 1 ... %d\n", node, CAN_NODE_MAX);
        return false;
    }
    for (int i = 0; i < this->nodeCount; i++)
    {
        if (this->nodes[i].node == node || !memcmp(this->nodes[i].uuid, n->uuid, 6))
        {
            printf("CAN: node %d or UUID %s configured twice\n", node, uuidHex);
            return false;
        }
    }

    n->node = (uint8_t)node;
    n->mandatory = mandatory;
    n->safeTimeout = CAN_SAFE_TIMEOUT_DEFAULT_S;
    strncpy(n->comment, comment ? comment : "", sizeof(n->comment) - 1);
    this->nodeCount++;

    printf("CAN: node %d = %s (%s), %s\n", node, uuidHex, n->comment, mandatory ? "mandatory" : "optional");
    return true;
}


bool CanHub::setSafeTimeout(int node, int seconds)
{
    canNodeEntry_t* n = (node >= 1 && node <= CAN_NODE_MAX) ? this->findNode((uint8_t)node) : nullptr;
    if (!n || seconds < 0 || seconds > 0xFFFF)
    {
        printf("CAN: node %d: Safe Timeout %d s, 0 ... 65535\n", node, seconds);
        return false;
    }
    n->safeTimeout = (uint16_t)seconds;
    if (seconds) printf("CAN: node %d: outputs off after %d s in the safe state\n", node, seconds);
    else printf("CAN: node %d: outputs keep their safe value\n", node);
    return true;
}


canNodeEntry_t* CanHub::findNode(uint8_t node)
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        if (this->nodes[i].node == node) return &this->nodes[i];
    }
    return nullptr;
}


bool CanHub::networkOk()
{
    for (int i = 0; i < this->nodeCount; i++)
    {
        const canNodeEntry_t* n = &this->nodes[i];
        if (n->mandatory && !(n->alive && n->cfgState == CFG_STATE_DONE)) return false;
    }
    return true;
}


void CanHub::sendIdentify()
{
    canFrame_t f = {};
    f.id = CAN_ID_LSS;
    f.len = 1;
    f.data[0] = LSS_IDENTIFY;
    this->can->send(f);
}


void CanHub::sendAssign(const uint8_t uuid[6], uint8_t node)
{
    canFrame_t f = {};
    f.id = CAN_ID_LSS;
    f.len = 8;
    f.data[0] = LSS_ASSIGN;
    memcpy(&f.data[1], uuid, 6);
    f.data[7] = node;
    this->can->send(f);
}


void CanHub::handleLssReply(const canFrame_t& frame, uint32_t now)
{
    if (frame.len != 8) return;

    canLssReply_t reply;
    memcpy(&reply, frame.data, sizeof(reply));

    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (memcmp(n->uuid, reply.uuid, 6)) continue;

        // known node: make sure it carries the configured number
        if (reply.node != n->node && (now - n->lastAssign) > 100)
        {
            this->sendAssign(n->uuid, n->node);
            n->lastAssign = now;
        }
        return;
    }

    // a node that is not in config.txt: report its UUID, and make sure it has no number
    this->rememberUnknown(reply.uuid, now);
    if (reply.node != 0) this->sendAssign(reply.uuid, 0);
}


void CanHub::rememberUnknown(const uint8_t uuid[6], uint32_t now)
{
    canUnknownEntry_t* slot = nullptr;
    for (int i = 0; i < CAN_UNKNOWN_MAX; i++)
    {
        canUnknownEntry_t* u = &this->unknown[i];
        if (u->used && !memcmp(u->uuid, uuid, 6))
        {
            u->lastSeen = now;
            return;
        }
        // free slot, else the one not seen for the longest time
        if (!slot || (slot->used && (!u->used || (now - u->lastSeen) > (now - slot->lastSeen)))) slot = u;
    }

    memcpy(slot->uuid, uuid, 6);
    slot->used = true;
    slot->printed = false;
    slot->lastSeen = now;
    this->unknownNew = true;
}


void CanHub::handleHeartbeat(const canFrame_t& frame, uint32_t now)
{
    uint8_t node = (uint8_t)(frame.id - CAN_ID_HEARTBEAT);
    if (frame.len != 8) return;

    canHeartbeat_t hb;
    memcpy(&hb, frame.data, sizeof(hb));

    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (n->node != node) continue;

        if (!n->alive) n->reported = true;
        n->alive = true;
        n->lastSeen = now;
        n->state = hb.state;
        n->errors = hb.errors;

        // configured, but the node reports it is not: it rebooted, send the configuration again
        if (n->cfgState == CFG_STATE_DONE && hb.state != NODE_STATE_RUNNING && hb.state != NODE_STATE_SAFE)
        {
            n->cfgState = CFG_STATE_NEEDED;
            n->cfgRetries = 0;
        }
        return;
    }
}


/***********************************************************************
    Configuration transfer (phase 2): BEGIN, one MODULE frame per module,
    END with a checksum, each one acknowledged by the node (stop and wait)
************************************************************************/

void CanHub::sendConfigStep(canNodeEntry_t* n, uint32_t now)
{
    canConfigFrame_t c;
    memset(&c, 0, sizeof(c));

    if (n->cfgStep == 0)
    {
        c.cmd = CFG_BEGIN;
        c.index = n->moduleCount;
    }
    else if (n->cfgStep <= n->moduleCount)
    {
        c.cmd = CFG_MODULE;
        c.index = (uint8_t)(n->cfgStep - 1);
        memcpy(&c.type, n->modules[c.index], 6);
    }
    else
    {
        uint16_t sum = 0;
        for (int i = 0; i < n->moduleCount; i++) sum = canConfigChecksum(sum, n->modules[i]);
        c.cmd = CFG_END;
        c.index = n->moduleCount;
        c.type = (uint8_t)sum;
        c.data[0] = (uint8_t)(sum >> 8);
    }

    canFrame_t f;
    f.id = CAN_ID_CONFIG + n->node;
    f.extended = false;
    f.len = sizeof(c);
    memcpy(f.data, &c, sizeof(c));
    this->can->send(f);
    n->cfgSentAt = now;                 // a frame that could not be queued is resent after the timeout
}


void CanHub::serviceConfig(canNodeEntry_t* n, uint32_t now)
{
    if (n->cfgState == CFG_STATE_NEEDED)
    {
        // after a transfer that timed out, wait before starting over
        if (n->cfgRetries > CAN_CONFIG_RETRIES && (now - n->cfgSentAt) < CAN_CONFIG_RESTART_MS) return;

        n->cfgState = CFG_STATE_SENDING;
        n->cfgStep = 0;
        n->cfgRetries = 0;
        this->sendConfigStep(n, now);
    }
    else if (n->cfgState == CFG_STATE_SENDING && (now - n->cfgSentAt) >= CAN_CONFIG_REPLY_MS)
    {
        if (++n->cfgRetries > CAN_CONFIG_RETRIES)
        {
            n->cfgState = CFG_STATE_NEEDED;
            n->cfgReport = CFG_REPORT_TIMEOUT;
            return;
        }
        this->sendConfigStep(n, now);
    }
}


void CanHub::handleConfigReply(const canFrame_t& frame, uint32_t now)
{
    canNodeEntry_t* n = this->findNode((uint8_t)(frame.id - CAN_ID_CONFIG_REPLY));
    if (!n || n->cfgState != CFG_STATE_SENDING || frame.len < sizeof(canConfigReply_t)) return;

    canConfigReply_t r;
    memcpy(&r, frame.data, sizeof(r));

    // the reply to the frame in flight, anything else is a late duplicate
    uint8_t cmd, index;
    if (n->cfgStep == 0) { cmd = CFG_BEGIN; index = n->moduleCount; }
    else if (n->cfgStep <= n->moduleCount) { cmd = CFG_MODULE; index = (uint8_t)(n->cfgStep - 1); }
    else { cmd = CFG_END; index = n->moduleCount; }
    if (r.cmd != cmd || r.index != index) return;

    if (r.status != CFG_OK)
    {
        n->cfgState = CFG_STATE_FAILED;
        n->cfgErrIndex = n->cfgStep;
        n->cfgErrStatus = r.status;
        n->cfgErrDetail = r.detail;
        n->cfgReport = CFG_REPORT_REJECTED;
        return;
    }

    if (cmd == CFG_END)
    {
        n->cfgState = CFG_STATE_DONE;
        n->commandSent = false;
        n->cfgReport = CFG_REPORT_DONE;
        n->inValues = n->inLost;
        n->lastFlags = 0xFF;            // send the first COMMAND right away
        // the node counts from 0 again, the position LinuxCNC sees carries on from where it was
        for (int i = 0; i < CAN_NODE_JOINTS; i++) n->jointRaw[i] = 0;
        n->jointPending = true;
        // the node configures its TMC drivers now, it reports them
        for (int i = 0; i < n->moduleCount; i++) n->tmcStatus[i] = TMC_STATUS_NONE;
        n->analogValid = false;             // temperatures from the next ANALOG frame
        n->pwmSent = false;                 // the duties right away
        n->rgbSent = false;                 // the colours too
        n->accelValid = false;              // accelerations from the next ACCEL frame
        n->accelStatus = ACCEL_STATUS_NONE; // the node reports it
        n->impactCount = 0;                 // the node counts from 0 again
        n->impactPeak = 0.0f;
        return;
    }

    n->cfgStep++;
    n->cfgRetries = 0;
    this->sendConfigStep(n, now);
}


uint16_t CanHub::runningMask()
{
    uint16_t mask = 0;
    for (int i = 0; i < this->nodeCount; i++)
    {
        const canNodeEntry_t* n = &this->nodes[i];
        if (n->alive && n->cfgState == CFG_STATE_DONE) mask |= (uint16_t)(1u << (n->node - 1));
    }
    return mask;
}


void CanHub::service(uint32_t now, bool quiet, bool safe, uint16_t outputs)
{
    this->quiet = quiet;
    if (!this->started)
    {
        this->started = true;
        this->bootStart = now;
    }
    this->can->service();

    canFrame_t f;
    int budget = 16;                                    // bounded work per main loop pass
    while (budget-- && this->can->receive(f))
    {
        if (f.extended)
        {
            if ((f.id & CAN_EXTID_LSS_MASK) == CAN_EXTID_LSS_REPLY) this->handleLssReply(f, now);
        }
        else if (f.id > CAN_ID_JOINT_FEEDBACK && f.id <= CAN_ID_JOINT_FEEDBACK + CAN_NODE_MAX)
        {
            this->handleJointFeedback(f);
        }
        else if (f.id > CAN_ID_EMCY && f.id <= CAN_ID_EMCY + CAN_NODE_MAX)
        {
            this->handleEmcy(f);
        }
        else if (f.id > CAN_ID_ANALOG && f.id <= CAN_ID_ANALOG + CAN_NODE_MAX)
        {
            this->handleAnalog(f);
        }
        else if (f.id > CAN_ID_ACCEL && f.id <= CAN_ID_ACCEL + CAN_NODE_MAX)
        {
            this->handleAccel(f);
        }
        else if (f.id > CAN_ID_STATUS && f.id <= CAN_ID_STATUS + CAN_NODE_MAX)
        {
            this->handleStatus(f);
        }
        else if (f.id > CAN_ID_CONFIG_REPLY && f.id <= CAN_ID_CONFIG_REPLY + CAN_NODE_MAX)
        {
            this->handleConfigReply(f, now);
        }
        else if (f.id > CAN_ID_HEARTBEAT && f.id <= CAN_ID_HEARTBEAT + CAN_NODE_MAX)
        {
            this->handleHeartbeat(f, now);
        }
    }

    // heartbeat timeouts, configuration, process data
    bool missing = false;
    for (int i = 0; i < this->nodeCount; i++)
    {
        canNodeEntry_t* n = &this->nodes[i];
        if (n->alive && (now - n->lastSeen) > CAN_NODE_TIMEOUT_MS)
        {
            n->alive = false;
            n->reported = true;
            n->cfgState = CFG_STATE_NEEDED;             // configure again when it is back
            n->cfgRetries = 0;
        }
        if (!n->alive)
        {
            missing = true;
            continue;
        }

        this->serviceConfig(n, now);
        if (n->cfgState == CFG_STATE_DONE) this->sendCommand(n, outputs, safe, now);
    }

    // fast while a configured node is missing; slow otherwise to find nodes added later
    // (unknown ones), but not while LinuxCNC runs: the bus is kept for process data then
    uint32_t identifyPeriod = (missing || this->nodeCount == 0) ? CAN_IDENTIFY_MS : CAN_IDLE_IDENTIFY_MS;
    if ((!quiet || missing) && (now - this->lastIdentify) >= identifyPeriod)
    {
        this->lastIdentify = now;
        this->sendIdentify();
    }

    for (int i = 0; i < CAN_UNKNOWN_MAX; i++)
    {
        canUnknownEntry_t* u = &this->unknown[i];
        if (u->used && (now - u->lastSeen) > CAN_UNKNOWN_FORGET_MS) u->used = false;
    }

    // once, after the nodes had time to answer; printed even if LinuxCNC already runs (hardly
    // this early): the user relies on it, and it costs the link one reconnect at most
    if (!this->bootReported && (now - this->bootStart) >= CAN_BOOT_REPORT_MS)
    {
        this->bootReported = true;
        this->bootReport();
    }

    if (!quiet && this->bootReported) this->report();
}


uint16_t CanHub::aliveMask()
{
    uint16_t mask = 0;
    for (int i = 0; i < this->nodeCount; i++)
    {
        if (this->nodes[i].alive) mask |= (uint16_t)(1u << (this->nodes[i].node - 1));
    }
    return mask;
}
