#include "AmsCore.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/***********************************************************************
    AMS node protocol and motion (AMS_PROTOCOL.md, AmsCore.h).
************************************************************************/

namespace {

const char* const STATE_NAMES[] = { "boot", "config", "run", "safe" };

// the slowest a ramp goes (steps/s), so a move always ends
const float MIN_SPEED = 20.0f;

bool parseInt(const char* text, long* value)
{
    if (text == nullptr || *text == '\0') return false;
    char* end = nullptr;
    long v = strtol(text, &end, 10);
    if (end == text || *end != '\0') return false;
    *value = v;
    return true;
}

bool parseIndex(const char* text, int limit, int* index)
{
    long v;
    if (!parseInt(text, &v) || v < 0 || v >= limit) return false;
    *index = (int)v;
    return true;
}

}  // namespace

uint8_t amsChecksum(const char* text, int len)
{
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) sum ^= (uint8_t)text[i];
    return sum;
}

bool amsParsePin(const char* text, uint8_t* pin)
{
    if (strcmp(text, "-") == 0) {
        *pin = AMS_PIN_NONE;
        return true;
    }
    // P<port>_<number>: PA_0 ... PK_15
    if (text[0] != 'P' || text[1] < 'A' || text[1] > 'K' || text[2] != '_') return false;
    long number;
    if (!parseInt(text + 3, &number) || number < 0 || number > 15) return false;
    *pin = (uint8_t)(((text[1] - 'A') << 4) | number);
    return true;
}

AmsCore::AmsCore(AmsIo& io, uint32_t tickHz, const char* board)
    : io_(io), tickHz_(tickHz), board_(board)
{
    lastReply_[0] = '\0';
}

void AmsCore::bootLine(char* out, int size) const
{
    char body[80];
    int len = snprintf(body, sizeof(body), "! boot ams %d %s", AMS_PROTOCOL_VERSION, board_);
    snprintf(out, size, "%s *%02X\n", body, amsChecksum(body, len));
}

bool AmsCore::inputValue(int i)
{
    const AmsInput& in = inputs_[i];
    if (!in.used) return false;
    return io_.read(in.pin) != ((in.flags & 1) != 0);
}

// --------------------------------------------------------------------- //
// lines                                                                  //
// --------------------------------------------------------------------- //

void AmsCore::line(const char* text, uint32_t nowMs, char* reply, int replySize)
{
    reply[0] = '\0';
    char buf[AMS_LINE_MAX + 1];
    int len = (int)strlen(text);
    if (len > AMS_LINE_MAX) return;                 // too long: noise, the host retries
    memcpy(buf, text, len + 1);
    if (len > 0 && buf[len - 1] == '\r') buf[--len] = '\0';

    // "*XX" at the end: the checksum of everything before " *"
    bool checked = false;
    char* star = strrchr(buf, '*');
    if (star != nullptr) {
        char* endp = nullptr;
        long sum = strtol(star + 1, &endp, 16);
        if (endp == star + 1 || *endp != '\0' || star - buf < 1 || star[-1] != ' ') return;
        if (amsChecksum(buf, (int)(star - 1 - buf)) != (uint8_t)sum) return;  // corrupt: silence
        star[-1] = '\0';
        checked = true;
    }

    // split: seq, command, arguments
    char* fields[12];
    int n = 0;
    for (char* p = strtok(buf, " "); p != nullptr && n < 12; p = strtok(nullptr, " ")) fields[n++] = p;
    if (n < 2) return;
    long seq;
    if (!parseInt(fields[0], &seq) || seq < 0 || seq > 255) return;

    // a retry of the last command: the same reply, the command does not run again
    if (seq == lastSeq_ && lastReply_[0] != '\0') {
        lastHostMs_ = nowMs;
        if (state_ == AMS_SAFE) state_ = AMS_RUN;
        snprintf(reply, replySize, "%s", lastReply_);
        return;
    }

    const char* cmd = fields[1];
    bool readOnly = strcmp(cmd, "HELLO") == 0 || strcmp(cmd, "STATUS") == 0;

    char values[AMS_REPLY_MAX - 24];
    values[0] = '\0';
    const char* errCode = nullptr;
    const char* errText = nullptr;
    bool ok;
    if (!checked && !readOnly) {
        ok = false;
        errCode = "checksum";
        errText = "commands that change something need *XX";
    } else {
        lastHostMs_ = nowMs;
        if (state_ == AMS_SAFE) state_ = AMS_RUN;   // the host is back
        ok = command(cmd, fields + 2, n - 2, nowMs, values, sizeof(values), &errCode, &errText);
    }

    char body[AMS_REPLY_MAX];
    int blen;
    if (ok)
        blen = snprintf(body, sizeof(body), values[0] ? "%ld ok %s" : "%ld ok%s", seq, values);
    else
        blen = snprintf(body, sizeof(body), "%ld err %s %s", seq, errCode, errText ? errText : "");
    if (blen >= (int)sizeof(body)) blen = sizeof(body) - 1;
    snprintf(reply, replySize, "%s *%02X\n", body, amsChecksum(body, blen));
    if (checked) {
        lastSeq_ = (int)seq;
        snprintf(lastReply_, sizeof(lastReply_), "%s", reply);
    }
}

bool AmsCore::command(const char* cmd, char** a, int n, uint32_t nowMs, char* values, int size,
                      const char** errCode, const char** errText)
{
    (void)nowMs;
    *errCode = "syntax";
    int i;

    static const char* const KNOWN[] = { "HELLO", "STATUS", "CLEAR", "MOTOR", "INPUT", "OUTPUT", "COMMIT",
                                         "HALT", "ENABLE", "STOP", "MOVE", "SET", "GATE", "ADC", "FOLLOW" };
    bool known = false;
    for (const char* k : KNOWN) known = known || strcmp(cmd, k) == 0;
    if (!known) {
        *errCode = "unknown";
        *errText = cmd;
        return false;
    }

    if (strcmp(cmd, "HELLO") == 0) {
        snprintf(values, size, "ams %d %s %s", AMS_PROTOCOL_VERSION, board_,
                 state_ == AMS_RUN && gated_ ? "gated" : STATE_NAMES[state_]);
        return true;
    }

    if (strcmp(cmd, "STATUS") == 0) {
        uint32_t in = 0, out = 0;
        for (int k = 0; k < AMS_MAX_INPUTS; k++)
            if (inputs_[k].used && inputValue(k)) in |= 1u << k;
        for (int k = 0; k < AMS_MAX_OUTPUTS; k++)
            if (outputs_[k].used && outputs_[k].value) out |= 1u << k;
        const char* name = state_ == AMS_RUN && gated_ ? "gated" : STATE_NAMES[state_];
        int len = snprintf(values, size, "%s %lX %lX", name, (unsigned long)in, (unsigned long)out);
        for (int k = 0; k < AMS_MAX_MOTORS && len < size; k++) {
            const AmsMotor& m = motors_[k];
            if (!m.used) continue;
            int flags = (m.active && !m.following ? 1 : 0) | (m.enabled ? 2 : 0) | (m.stoppedByInput ? 4 : 0)
                        | (m.following ? 8 : 0) | (m.limitHit ? 16 : 0);
            len += snprintf(values + len, size - len, " %ld:%d", (long)m.position, flags);
        }
        // protocol 2: the analog channels, "a<i>:<0 ... 10000>"
        for (int k = 0; k < AMS_MAX_ANALOG && len < size; k++)
            if (analog_[k].used)
                len += snprintf(values + len, size - len, " a%d:%ld", k,
                                (long)(analog_[k].value * AMS_ANALOG_SCALE + 0.5f));
        return true;
    }

    if (strcmp(cmd, "CLEAR") == 0) {
        releaseAll();
        state_ = AMS_BOOT;
        return true;
    }

    if (strcmp(cmd, "GATE") == 0 || strcmp(cmd, "ADC") == 0) {
        if (state_ != AMS_BOOT && state_ != AMS_CONFIG) {
            *errCode = "state";
            *errText = "CLEAR first";
            return false;
        }
        uint8_t pin;
        if (cmd[0] == 'G') {
            // GATE <pin> <flags>: an input that must be on for any motor to move
            long flags;
            if (n != 2 || !amsParsePin(a[0], &pin) || pin == AMS_PIN_NONE || !parseInt(a[1], &flags)) {
                *errText = "GATE <pin> <flags>";
                return false;
            }
            gatePin_ = pin;
            gateFlags_ = (uint8_t)flags;
        } else {
            // ADC <i> <pin>: an analog channel
            if (n != 2 || !amsParsePin(a[1], &pin) || pin == AMS_PIN_NONE) { *errText = "ADC <i> <pin>"; return false; }
            if (!parseIndex(a[0], AMS_MAX_ANALOG, &i)) { *errCode = "index"; *errText = "analog index"; return false; }
            analog_[i].pin = pin;
            analog_[i].used = true;
            analog_[i].primed = false;
        }
        state_ = AMS_CONFIG;
        return true;
    }

    if (strcmp(cmd, "MOTOR") == 0 || strcmp(cmd, "INPUT") == 0 || strcmp(cmd, "OUTPUT") == 0) {
        if (state_ != AMS_BOOT && state_ != AMS_CONFIG) {
            *errCode = "state";
            *errText = "CLEAR first";
            return false;
        }
        long flags;
        if (cmd[0] == 'M') {
            uint8_t step, dir, enable;
            if (n != 5 || !parseIndex(a[0], AMS_MAX_MOTORS, &i)) { *errText = "MOTOR <i> <step> <dir> <enable> <flags>"; return false; }
            if (!amsParsePin(a[1], &step) || !amsParsePin(a[2], &dir) || !amsParsePin(a[3], &enable) || !parseInt(a[4], &flags)) {
                *errText = "bad pin or flags";
                return false;
            }
            if (step == AMS_PIN_NONE || dir == AMS_PIN_NONE) { *errCode = "pin"; *errText = "step and dir are needed"; return false; }
            AmsMotor& m = motors_[i];
            m.step = step; m.dir = dir; m.enable = enable; m.flags = (uint8_t)flags; m.used = true;
        } else {
            uint8_t pin;
            if (n != 3 || !amsParsePin(a[1], &pin) || pin == AMS_PIN_NONE || !parseInt(a[2], &flags)) {
                *errText = cmd[0] == 'I' ? "INPUT <i> <pin> <flags>" : "OUTPUT <i> <pin> <flags>";
                return false;
            }
            if (cmd[0] == 'I') {
                if (!parseIndex(a[0], AMS_MAX_INPUTS, &i)) { *errCode = "index"; *errText = "input index"; return false; }
                inputs_[i].pin = pin; inputs_[i].flags = (uint8_t)flags; inputs_[i].used = true;
            } else {
                if (!parseIndex(a[0], AMS_MAX_OUTPUTS, &i)) { *errCode = "index"; *errText = "output index"; return false; }
                outputs_[i].pin = pin; outputs_[i].flags = (uint8_t)flags; outputs_[i].used = true;
            }
        }
        state_ = AMS_CONFIG;
        return true;
    }

    if (strcmp(cmd, "COMMIT") == 0) {
        if (state_ != AMS_CONFIG) { *errCode = "state"; *errText = "nothing to commit"; return false; }
        if (!apply(errText)) {
            *errCode = "config";
            releaseAll();
            state_ = AMS_BOOT;
            return false;
        }
        int nm = 0, ni = 0, no = 0;
        for (auto& m : motors_) nm += m.used;
        for (auto& in : inputs_) ni += in.used;
        for (auto& o : outputs_) no += o.used;
        snprintf(values, size, "%d %d %d", nm, ni, no);
        state_ = AMS_RUN;
        return true;
    }

    // everything below needs a configuration
    if (state_ != AMS_RUN) {
        *errCode = "state";
        *errText = "not configured";
        return false;
    }

    if (strcmp(cmd, "HALT") == 0) {
        for (auto& m : motors_) {
            stopMotor(m);
            m.enabled = false;
        }
        updateEnables();
        return true;
    }

    if (strcmp(cmd, "ENABLE") == 0 || strcmp(cmd, "STOP") == 0 || strcmp(cmd, "MOVE") == 0
        || strcmp(cmd, "FOLLOW") == 0) {
        if (n < 1 || !parseIndex(a[0], AMS_MAX_MOTORS, &i) || !motors_[i].used) {
            *errCode = "index";
            *errText = "no such motor";
            return false;
        }
        AmsMotor& m = motors_[i];

        // the gate is off (E-stop): nothing may start
        bool starts = cmd[0] == 'M' || ((cmd[0] == 'E' || cmd[0] == 'F') && n >= 2 && strcmp(a[1], "0") != 0);
        if (starts && gated_) {
            *errCode = "gate";
            *errText = "the enable input is off";
            return false;
        }

        if (cmd[0] == 'F') {
            // FOLLOW <i> 0 | FOLLOW <i> <A<n>|I<n>> <setpoint> <band> <speed> <accel> <limit>
            if (n == 2 && strcmp(a[1], "0") == 0) {
                if (m.following) stopMotor(m);
                return true;
            }
            long setpoint, band, speed, accel, limit;
            int source;
            const char* usage = "FOLLOW <i> <A<n>|I<n>> <setpoint> <band> <speed> <accel> <limit>";
            if (n != 7 || (a[1][0] != 'A' && a[1][0] != 'I') || !parseInt(a[2], &setpoint) || !parseInt(a[3], &band)
                || !parseInt(a[4], &speed) || !parseInt(a[5], &accel) || !parseInt(a[6], &limit)) {
                *errText = usage;
                return false;
            }
            bool analog = a[1][0] == 'A';
            if (!parseIndex(a[1] + 1, analog ? AMS_MAX_ANALOG : AMS_MAX_INPUTS, &source)
                || (analog ? !analog_[source].used : !inputs_[source].used)) {
                *errCode = "index";
                *errText = analog ? "no such analog channel" : "no such input";
                return false;
            }
            if (speed <= 0 || (uint32_t)speed > tickHz_ / 2 || accel < 0 || limit < 0 || (analog && band == 0)) {
                *errText = "speed 1 ... tick/2 steps/s, accel >= 0, limit >= 0, band != 0";
                return false;
            }
            if (m.active && !m.following) { *errCode = "busy"; *errText = "motor is moving"; return false; }
            m.followAnalog = analog ? (int8_t)source : -1;
            m.followInput = analog ? -1 : (int8_t)source;
            m.setpoint = (float)setpoint / AMS_ANALOG_SCALE;
            m.band = (float)band / AMS_ANALOG_SCALE;
            m.maxSpeed = (float)speed;
            m.accel = (float)accel;
            m.limitSteps = (uint32_t)limit;
            m.saturatedSteps = 0;
            m.limitHit = false;
            m.stoppedByInput = false;
            m.stopInput = -1;
            if (!m.following) {
                m.speed = 0;
                m.increment = 0;
                m.phase = 0;
                m.direction = 1;
                io_.write(m.dir, (m.flags & 1) == 0);   // forward: feeding
                m.followPosition = m.position;
            }
            m.enabled = true;
            updateEnables();
            m.remaining = 0x7FFFFFFF;
            m.following = true;
            m.active = true;                // last: the tick starts with it
            return true;
        }

        if (cmd[0] == 'E') {
            long on;
            if (n != 2 || !parseInt(a[1], &on)) { *errText = "ENABLE <i> <0|1>"; return false; }
            if (!on) stopMotor(m);
            m.enabled = on != 0;
            updateEnables();
            return true;
        }

        if (cmd[0] == 'S') {
            if (m.following) {
                stopMotor(m);
            } else if (m.active && m.accel > 0) {
                // decelerate: as many steps as it takes to come to a stop
                uint32_t need = (uint32_t)(m.speed * m.speed / (2.0f * m.accel)) + 1;
                if (need < m.remaining) m.remaining = need;
            } else {
                stopMotor(m);
            }
            return true;
        }

        // MOVE <i> <steps> <speed> <accel> [<input> <level>]
        long steps, speed, accel, input = -1, level = 1;
        if ((n != 4 && n != 6) || !parseInt(a[1], &steps) || !parseInt(a[2], &speed) || !parseInt(a[3], &accel)
            || (n == 6 && (!parseInt(a[4], &input) || !parseInt(a[5], &level)))) {
            *errText = "MOVE <i> <steps> <speed> <accel> [<input> <level>]";
            return false;
        }
        if (speed <= 0 || (uint32_t)speed > tickHz_ / 2 || accel < 0) {
            *errText = "speed 1 ... tick/2 steps/s, accel >= 0";
            return false;
        }
        if (input >= 0 && (input >= AMS_MAX_INPUTS || !inputs_[input].used)) {
            *errCode = "index";
            *errText = "no such input";
            return false;
        }
        if (m.active) { *errCode = "busy"; *errText = "motor is moving"; return false; }

        m.stoppedByInput = false;
        if (steps == 0) return true;
        if (input >= 0 && inputValue((int)input) == (level != 0)) {
            m.stoppedByInput = true;    // already there
            return true;
        }
        m.enabled = true;
        updateEnables();
        m.direction = steps > 0 ? 1 : -1;
        io_.write(m.dir, (steps > 0) != ((m.flags & 1) != 0));
        m.maxSpeed = (float)speed;
        m.accel = (float)accel;
        m.speed = accel > 0 ? MIN_SPEED : m.maxSpeed;
        if (m.speed > m.maxSpeed) m.speed = m.maxSpeed;
        m.stopInput = (int8_t)input;
        m.stopLevel = level != 0;
        m.phase = 0;
        m.remaining = (uint32_t)(steps > 0 ? steps : -steps);
        m.increment = (uint32_t)(m.speed * 4294967296.0f / (float)tickHz_);
        m.active = true;                // last: the tick starts with it
        return true;
    }

    if (strcmp(cmd, "SET") == 0) {
        long on;
        if (n != 2 || !parseIndex(a[0], AMS_MAX_OUTPUTS, &i) || !outputs_[i].used || !parseInt(a[1], &on)) {
            *errCode = "index";
            *errText = "SET <output> <0|1>";
            return false;
        }
        outputs_[i].value = on != 0;
        io_.write(outputs_[i].pin, outputs_[i].value != ((outputs_[i].flags & 1) != 0));
        return true;
    }

    return false;   // not reached: KNOWN above
}

// --------------------------------------------------------------------- //
// configuration                                                          //
// --------------------------------------------------------------------- //

// another module has the pin (motors may share an enable pin)
bool AmsCore::pinTaken(uint8_t pin, int motorIndex) const
{
    int uses = 0;
    for (int k = 0; k < AMS_MAX_MOTORS; k++) {
        const AmsMotor& m = motors_[k];
        if (!m.used) continue;
        uses += (m.step == pin) + (m.dir == pin);
        if (m.enable == pin && motorIndex < 0) uses++;
    }
    for (const auto& in : inputs_) uses += in.used && in.pin == pin;
    for (const auto& o : outputs_) uses += o.used && o.pin == pin;
    for (const auto& an : analog_) uses += an.used && an.pin == pin;
    uses += gatePin_ != AMS_PIN_NONE && gatePin_ == pin;
    return uses > 1;
}

bool AmsCore::apply(const char** errText)
{
    // check everything first: nothing is touched by a rejected configuration
    for (int k = 0; k < AMS_MAX_MOTORS; k++) {
        const AmsMotor& m = motors_[k];
        if (!m.used) continue;
        const uint8_t pins[3] = { m.step, m.dir, m.enable };
        for (int p = 0; p < 3; p++) {
            uint8_t pin = pins[p];
            if (pin == AMS_PIN_NONE) continue;
            if (!io_.pinExists(pin) || io_.pinReserved(pin)) { *errText = "motor pin does not exist or is reserved"; return false; }
            if (p < 2 && pinTaken(pin, k)) { *errText = "motor pin used twice"; return false; }
        }
        // a shared enable pin must not be anything but enable pins
        if (m.enable != AMS_PIN_NONE) {
            for (const auto& o : motors_)
                if (o.used && (o.step == m.enable || o.dir == m.enable)) { *errText = "enable pin is another motor's step / dir"; return false; }
            for (const auto& in : inputs_)
                if (in.used && in.pin == m.enable) { *errText = "enable pin is an input"; return false; }
            for (const auto& o : outputs_)
                if (o.used && o.pin == m.enable) { *errText = "enable pin is an output"; return false; }
        }
    }
    for (const auto& in : inputs_)
        if (in.used && (!io_.pinExists(in.pin) || io_.pinReserved(in.pin) || pinTaken(in.pin, -1))) {
            *errText = "input pin does not exist, is reserved or used twice";
            return false;
        }
    for (const auto& o : outputs_)
        if (o.used && (!io_.pinExists(o.pin) || io_.pinReserved(o.pin) || pinTaken(o.pin, -1))) {
            *errText = "output pin does not exist, is reserved or used twice";
            return false;
        }

    for (const auto& an : analog_)
        if (an.used && (!io_.pinExists(an.pin) || io_.pinReserved(an.pin) || !io_.analogCapable(an.pin)
                        || pinTaken(an.pin, -1))) {
            *errText = "analog pin has no ADC, is reserved or used twice";
            return false;
        }
    if (gatePin_ != AMS_PIN_NONE && (!io_.pinExists(gatePin_) || io_.pinReserved(gatePin_) || pinTaken(gatePin_, -1))) {
        *errText = "gate pin does not exist, is reserved or used twice";
        return false;
    }

    for (auto& m : motors_) {
        if (!m.used) continue;
        m.position = 0;
        m.enabled = false;
        m.active = false;
        io_.configureOutput(m.step, false);
        io_.configureOutput(m.dir, false);
    }
    updateEnables();
    for (const auto& in : inputs_)
        if (in.used) io_.configureInput(in.pin, (in.flags >> 1) & 3);
    for (auto& o : outputs_) {
        if (!o.used) continue;
        o.value = (o.flags & 2) != 0;
        io_.configureOutput(o.pin, o.value != ((o.flags & 1) != 0));
    }
    for (auto& an : analog_)
        if (an.used) io_.configureAnalog(an.pin);
    if (gatePin_ != AMS_PIN_NONE) io_.configureInput(gatePin_, (gateFlags_ >> 1) & 3);
    gated_ = gatePin_ != AMS_PIN_NONE && !gateOpen();
    return true;
}

void AmsCore::releaseAll()
{
    for (auto& m : motors_) {
        m.active = false;
        if (m.used) {
            io_.release(m.step);
            io_.release(m.dir);
            if (m.enable != AMS_PIN_NONE) io_.release(m.enable);
        }
        m = AmsMotor();
    }
    for (auto& in : inputs_) {
        if (in.used) io_.release(in.pin);
        in = AmsInput();
    }
    for (auto& o : outputs_) {
        if (o.used) io_.release(o.pin);
        o = AmsOutput();
    }
    for (auto& an : analog_) {
        if (an.used) io_.release(an.pin);
        an = AmsAnalog();
    }
    if (gatePin_ != AMS_PIN_NONE) io_.release(gatePin_);
    gatePin_ = AMS_PIN_NONE;
    gateFlags_ = 0;
    gated_ = false;
}

// every enable pin on while any of its motors is enabled
void AmsCore::updateEnables()
{
    for (int k = 0; k < AMS_MAX_MOTORS; k++) {
        const AmsMotor& m = motors_[k];
        if (!m.used || m.enable == AMS_PIN_NONE) continue;
        bool first = true, on = false;
        for (int j = 0; j < AMS_MAX_MOTORS; j++) {
            const AmsMotor& o = motors_[j];
            if (!o.used || o.enable != m.enable) continue;
            if (j < k) { first = false; break; }
            on = on || o.enabled;
        }
        if (!first) continue;
        bool activeHigh = (m.flags & 2) != 0;
        io_.configureOutput(m.enable, on == activeHigh);
    }
}

void AmsCore::stopMotor(AmsMotor& m)
{
    m.active = false;
    m.following = false;
    m.increment = 0;
    m.remaining = 0;
    m.speed = 0;
    if (m.stepHigh && m.used) {
        io_.write(m.step, false);
        m.stepHigh = false;
    }
}

void AmsCore::safeState()
{
    for (auto& m : motors_) {
        stopMotor(m);
        m.enabled = false;
    }
    updateEnables();
    for (auto& o : outputs_) {
        if (!o.used) continue;
        o.value = (o.flags & 2) != 0;
        io_.write(o.pin, o.value != ((o.flags & 1) != 0));
    }
    state_ = AMS_SAFE;
}

// --------------------------------------------------------------------- //
// motion                                                                 //
// --------------------------------------------------------------------- //

bool AmsCore::poll(uint32_t nowMs, char* event, int eventSize)
{
    float dt = polled_ ? (float)(uint32_t)(nowMs - lastPollMs_) / 1000.0f : 0.0f;
    lastPollMs_ = nowMs;
    polled_ = true;

    if (state_ == AMS_RUN && (uint32_t)(nowMs - lastHostMs_) > AMS_HOST_TIMEOUT_MS) {
        safeState();
        const char* body = "! safe";
        snprintf(event, eventSize, "%s *%02X\n", body, amsChecksum(body, (int)strlen(body)));
        return true;
    }
    if (state_ != AMS_RUN) return false;

    readAnalog(nowMs);
    // the gate: everything stops at once while it is off
    if (gatePin_ != AMS_PIN_NONE) {
        bool open = gateOpen();
        if (open == gated_) {
            gated_ = !open;
            if (gated_) gate();
            const char* body = gated_ ? "! gated" : "! ungated";
            snprintf(event, eventSize, "%s *%02X\n", body, amsChecksum(body, (int)strlen(body)));
            return true;
        }
    }

    for (int k = 0; k < AMS_MAX_MOTORS; k++) {
        AmsMotor& m = motors_[k];
        if (!m.used || !m.active) continue;
        if (m.following) {
            if (follow(m, k, dt, event, eventSize)) return true;
            continue;
        }

        if (m.stopInput >= 0 && inputValue(m.stopInput) == m.stopLevel) {
            stopMotor(m);
            m.stoppedByInput = true;
            continue;
        }

        float v = m.maxSpeed;
        if (m.accel > 0) {
            // up by accel * dt, never faster than what still stops in the remaining steps
            float up = m.speed + m.accel * dt;
            float down = sqrtf(2.0f * m.accel * (float)m.remaining);
            v = up < v ? up : v;
            v = down < v ? down : v;
            if (v < MIN_SPEED) v = MIN_SPEED < m.maxSpeed ? MIN_SPEED : m.maxSpeed;
        }
        m.speed = v;
        if (m.active) m.increment = (uint32_t)(v * 4294967296.0f / (float)tickHz_);
    }
    return false;
}

// timer interrupt: at most one step per motor every second tick (high, then low)
void AmsCore::tick()
{
    for (auto& m : motors_) {
        if (m.stepHigh) {
            io_.write(m.step, false);
            m.stepHigh = false;
            // the phase still runs on: no overflow now, the increment is at most 2^31 (tick / 2)
        }
        if (!m.active) continue;
        uint32_t before = m.phase;
        m.phase += m.increment;
        if (m.phase >= before) continue;    // no overflow: no step this tick
        io_.write(m.step, true);
        m.stepHigh = true;
        m.position += m.direction;
        if (--m.remaining == 0) {
            m.active = false;
            m.increment = 0;
        }
    }
}

// --------------------------------------------------------------------- //
// protocol 2: gate, analog channels, FOLLOW                              //
// --------------------------------------------------------------------- //

bool AmsCore::gateOpen()
{
    return io_.read(gatePin_) != ((gateFlags_ & 1) != 0);
}

// the gate went off: every motor stops at once and lets go (as HALT)
void AmsCore::gate()
{
    for (auto& m : motors_) {
        stopMotor(m);
        m.enabled = false;
    }
    updateEnables();
}

// once a millisecond: every channel, lightly filtered (a time constant of ~5 ms)
void AmsCore::readAnalog(uint32_t nowMs)
{
    if (nowMs == lastAnalogMs_) return;
    lastAnalogMs_ = nowMs;
    for (auto& an : analog_) {
        if (!an.used) continue;
        float raw = io_.readAnalog(an.pin);
        an.value = an.primed ? an.value + (raw - an.value) * 0.2f : raw;
        an.primed = true;
    }
}

// a following motor: its speed from the sensor; true and an event when it hit its limit
bool AmsCore::follow(AmsMotor& m, int index, float dt, char* event, int eventSize)
{
    float demand;
    if (m.followAnalog >= 0) {
        demand = (analog_[m.followAnalog].value - m.setpoint) / m.band;
        if (demand > 1) demand = 1;
        if (demand < 0) demand = 0;         // feed only: the extruder takes what is too much
    } else {
        demand = inputValue(m.followInput) ? 1.0f : 0.0f;
    }

    // fed at (nearly) full demand for limitSteps: nothing arrives -> jam or runout
    int32_t fed = m.position - m.followPosition;
    m.followPosition = m.position;
    if (demand >= 0.95f) m.saturatedSteps += (uint32_t)(fed > 0 ? fed : 0);
    else m.saturatedSteps = 0;
    if (m.limitSteps > 0 && m.saturatedSteps >= m.limitSteps) {
        stopMotor(m);
        m.limitHit = true;
        char body[32];
        int len = snprintf(body, sizeof(body), "! follow %d limit", index);
        snprintf(event, eventSize, "%s *%02X\n", body, amsChecksum(body, len));
        return true;
    }

    float target = demand * m.maxSpeed;
    if (m.accel > 0) {
        float step = m.accel * dt;
        if (m.speed < target) m.speed = m.speed + step < target ? m.speed + step : target;
        else m.speed = m.speed - step > target ? m.speed - step : target;
    } else {
        m.speed = target;
    }
    m.remaining = 0x7FFFFFFF;
    m.increment = m.speed >= 1.0f ? (uint32_t)(m.speed * 4294967296.0f / (float)tickHz_) : 0;
    return false;
}
