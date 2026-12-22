#ifndef CANPROTOCOL_H
#define CANPROTOCOL_H

/***********************************************************************
    Remora CAN expansion protocol, version 1 (see CAN_PROTOCOL.md)

    The Remora board that talks SPI to LinuxCNC is the hub, expansion boards
    (e.g. BTT EBB42 toolhead boards) are nodes. Classic CAN, 8 byte frames,
    11-bit identifiers with the node number in the low bits, CANopen style:

        0x080           SYNC            hub  -> all     reserved
        0x080 + node    EMCY            node -> hub     status / fault report, e.g. TMC driver
        0x100 + node    JOINT           hub  -> node    step generator commands, every servo period
        0x180 + node    JOINT FEEDBACK  node -> hub     step counts, answer to every JOINT
        0x200 + node    COMMAND         hub  -> node    process data (phase 3/4)
        0x280 + node    STATUS          node -> hub     process data (phase 3/4)
        0x300 + node    PWM             hub  -> node    PWM duties (fans, heaters)
        0x380 + node    ANALOG          node -> hub     ADC readings (thermistors), every 100 ms
        0x400 + node    RGB             hub  -> node    LED segment colours (WS2812 chains)
        0x480 + node    ACCEL           node -> hub     accelerometer (ADXL345), every ms
        0x580 + node    CONFIG REPLY    node -> hub     configuration transfer (phase 2)
        0x600 + node    CONFIG          hub  -> node    configuration transfer (phase 2)
        0x700 + node    HEARTBEAT       node -> hub     node alive, state
        0x7E5           LSS             hub  -> all     identify / assign node numbers
        0x1Exxxxxx ext  LSS REPLY       node -> hub     identity, extended id 0x1E000000 | UUID bits 0-23

    Nodes are identified by a 48-bit UUID derived from the STM32 96-bit unique
    ID. Unassigned nodes all answer IDENTIFY at the same time, so the replies
    use an extended identifier containing 24 bits of the UUID: CAN arbitration
    then serialises them instead of corrupting each other.
************************************************************************/

#include <stdint.h>

#define CAN_PROTOCOL_VERSION    10          // 2: config and digital I/O, 3: joints, 4: TMC2209, 5: analog, 6: PWM, 7: RGB,
                                            // 8: accelerometer, 9: impact detection, 10: position-target motors

#define CAN_NODE_MAX            15          // node numbers 1 ... 15

// standard identifiers
#define CAN_ID_SYNC             0x080
#define CAN_ID_EMCY             0x080       // + node
#define CAN_ID_JOINT            0x100       // + node
#define CAN_ID_JOINT_FEEDBACK   0x180       // + node
#define CAN_ID_COMMAND          0x200       // + node
#define CAN_ID_STATUS           0x280       // + node
#define CAN_ID_PWM              0x300       // + node
#define CAN_ID_ANALOG           0x380       // + node
#define CAN_ID_RGB              0x400       // + node
#define CAN_ID_ACCEL            0x480       // + node
#define CAN_ID_POS_CMD          0x500       // + node: position-target motor command
#define CAN_ID_POS_STATUS       0x540       // + node: position-target motor status
#define CAN_ID_CONFIG_REPLY     0x580       // + node
#define CAN_ID_CONFIG           0x600       // + node
#define CAN_ID_HEARTBEAT        0x700       // + node
#define CAN_ID_LSS              0x7E5

// extended identifier for LSS replies: base | low 24 bits of the UUID
#define CAN_EXTID_LSS_REPLY     0x1E000000u     // bits 25-28, the UUID uses bits 0-23
#define CAN_EXTID_LSS_MASK      0x1F000000u

// LSS commands, byte 0 of a CAN_ID_LSS frame
#define LSS_IDENTIFY            0x01        // all nodes reply with their identity
#define LSS_ASSIGN              0x02        // bytes 1-6 UUID, byte 7 node number (0 = unassign)

// node states, byte 0 of HEARTBEAT and byte 6 of an LSS reply
#define NODE_STATE_UNASSIGNED   0x00
#define NODE_STATE_PREOP        0x01        // node number assigned, not configured
#define NODE_STATE_RUNNING      0x02        // configured, process data running (phase 2+)
#define NODE_STATE_SAFE         0x03        // lost the hub, outputs in their safe state

#define CAN_HEARTBEAT_MS        100         // node heartbeat period
#define CAN_NODE_TIMEOUT_MS     350         // hub: node lost after this long without heartbeat
#define CAN_IDENTIFY_MS         1000        // hub: IDENTIFY period while nodes are missing

// configuration transfer (phase 2), CONFIG frames hub -> node, byte 0:
#define CFG_BEGIN               0x01        // byte 1 module count; outputs go to their safe state, pins released
#define CFG_MODULE              0x02        // byte 1 index, byte 2 module type, bytes 3-7 module data
#define CFG_END                 0x03        // byte 1 module count, bytes 2-3 checksum: node applies, state RUNNING
#define CFG_INFO                0x04        // which firmware: answered in any state once the node has a number.
                                            // Older nodes do not answer. The reply has 8 bytes: CFG_INFO, 0,
                                            // CFG_OK, the git commit (first 8 digits, u32 little endian; 0:
                                            // unknown), CFG_INFO_* flags
#define CFG_INFO_DIRTY          0x01        // built from changed files
// CONFIG REPLY node -> hub: byte 0 command, byte 1 index (count for BEGIN / END), byte 2 status, byte 3 detail

// CONFIG REPLY status
#define CFG_OK                  0
#define CFG_ERR_TYPE            1           // unknown module type
#define CFG_ERR_PIN             2           // pin does not exist on this board
#define CFG_ERR_RESERVED        3           // pin used by the node itself (CAN, USB)
#define CFG_ERR_PIN_USED        4           // pin used by two modules
#define CFG_ERR_FULL            5           // too many modules
#define CFG_ERR_SEQUENCE        6           // frame out of order
#define CFG_ERR_CHECKSUM        7           // END: count or checksum does not match
#define CFG_ERR_BIT             8           // local data bit out of range or used twice
#define CFG_ERR_JOINT           9           // local joint out of range or used twice
#define CFG_ERR_VALUE           10          // module setting out of range (e.g. TMC2209 microsteps)
#define CFG_ERR_NOT_ANALOG      11          // analog input on a pin without ADC
#define CFG_ERR_NOT_RGB         12          // LED chain on a pin without a free timer channel / DMA
#define CFG_ERR_NOT_SPI         13          // accelerometer: SCK, MOSI, MISO are not the pins of one SPI

#define CAN_MODULES_MAX         24          // modules per node
#define CAN_CONFIG_REPLY_MS     50          // hub: resend a config frame without reply after this
#define CAN_CONFIG_RETRIES      3           // then start over after CAN_CONFIG_RESTART_MS
#define CAN_CONFIG_RESTART_MS   1000

// module types, a module record is type + 5 data bytes
#define MODULE_DIGITAL_PIN      0x01        // data: pin, flags (DPIN_*), local data bit, 0, 0
#define MODULE_STEPGEN          0x02        // data: step pin, 0, local joint, direction pin, enable pin
#define MODULE_TMC2209          0x03        // data: UART pin, TMC_* flags, current / 10 mA, Rsense mOhm, stall threshold
#define MODULE_ANALOG_IN        0x04        // data: ADC pin, 0, local analog index, 0, 0
#define MODULE_PWM              0x05        // data: pin, safe duty %, local PWM index, period in base ticks (16 bit)
#define MODULE_RGB              0x06        // data: pin, colour order (rgbColor.h), local segment, first LED (0 ...), LEDs
#define MODULE_ACCEL            0x07        // data: CS pin, ACCEL_* flags, SCK pin, MOSI pin, MISO pin
#define MODULE_IMPACT           0x08        // data: CAN_PIN_NONE, threshold 0.1 g, local input bit, hold 10 ms, cutoff 10 Hz
#define MODULE_POS_MOTOR        0x09        // data: step pin, POS_FLAG_*, local motor (0..7), dir pin, enable pin

// position-target motors (slow links: serial IO boards): the board ramps to the latest target
// position with max speed and accel, so lost or late frames cause no lasting error.
#define CAN_NODE_POS_MOTORS     8
#define POS_FLAG_DIR_INV        0x01        // invert direction pin
#define POS_FLAG_EN_HIGH        0x02        // enable pin is active high (default: active low)
#define POS_CMD_TARGET          0x00        // bytes 1..4 targetSteps (i32 LE), 5..6 maxSpeed (Hz/10), 7 accel (Hz/s / 200)
#define POS_CMD_STOP            0x01        // byte 1: bit 0 = hard stop (0 = decel)
#define POS_CMD_SET_STOP_IN     0x02        // byte 1: local input bit (0xFF = none), byte 2: target level (0/1)
#define POS_CMD_ZERO            0x03        // reset step counter to 0 (when idle)
#define POS_ST_MOVING           0x10
#define POS_ST_ON_INPUT         0x20
#define POS_ST_ENABLED          0x40
#define POS_STOP_IN_NONE        0xFF
#define CAN_POS_STATUS_MOVE_MS  20
#define CAN_POS_STATUS_IDLE_MS  100

// PWM outputs: software PWM in the node base thread, one period = period base ticks
// (CAN_NODE_BASE_FREQ). PWM frame hub -> node: per local output i a 16-bit duty,
// 0 ... CAN_PWM_FULL, little endian; on a change at most every CAN_PWM_MIN_MS, and every
// CAN_PWM_REFRESH_MS. Without the hub / LinuxCNC (COMMAND) the outputs run the safe duty.
#define CAN_NODE_PWM            4           // PWM outputs per node, fits one 8 byte frame
#define CAN_PWM_FULL            10000       // duty 100.00 %
#define CAN_PWM_MIN_PERIOD      40          // base ticks, 1 ms: 2.5 % resolution
#define CAN_PWM_MIN_MS          10
#define CAN_PWM_REFRESH_MS      100

// RGB LED chains (WS2812 / SK6812): one MODULE_RGB per segment, the segments on one pin are one
// chain of max(first + LEDs) LEDs (gaps between segments are sent off, LEDs after the last segment
// are not driven: cover the whole chain with segments). RGB frame hub -> node: byte 0 the first
// local segment k, then per segment k, k + 1 three bytes R, G, B (up to two per frame); on a change
// at most every CAN_RGB_MIN_MS and every CAN_RGB_REFRESH_MS. Off while the hub or LinuxCNC is gone.
#define CAN_NODE_RGB            4           // segments per node
#define CAN_NODE_RGB_CHAINS     2           // LED chains (pins) per node
#define CAN_RGB_PER_FRAME       2
#define CAN_RGB_MIN_MS          20
#define CAN_RGB_REFRESH_MS      1000

// accelerometer (ADXL345 on SPI, one per node): the node reads the sensor's FIFO in its main loop
// and sends, every CAN_ACCEL_MS with new samples, their average in ACCEL: X, Y, Z as int16 little
// endian in the sensor's full resolution counts (ACCEL_G_PER_COUNT), byte 6 the impact peak since
// the last frame (0.1 g, 0 without impact detection), byte 7 ACCEL_FRAME_* flags. The hub maps the axes and writes mm/s^2 into the
// LinuxCNC process variables. Flags of the module: bits 0-1 range (2, 4, 8, 16 g), bits 4-7 the
// output data rate as the ADXL345 BW_RATE code (0x0A 100 Hz ... 0x0F 3200 Hz)
#define ACCEL_RANGE_MASK        0x03        // 0: +-2 g ... 3: +-16 g
#define ACCEL_RATE_SHIFT        4
#define ACCEL_RATE_MIN          0x0A        // 100 Hz
#define ACCEL_RATE_MAX          0x0F        // 3200 Hz
#define ACCEL_G_PER_COUNT       0.0039f     // full resolution: 3.9 mg per count in every range
#define ACCEL_FRAME_OVERRUN     0x01        // the sensor's FIFO was full: samples lost since the last frame
#define CAN_ACCEL_MS            1

// impact detection (MODULE_IMPACT, after the node's MODULE_ACCEL): every sensor sample through a
// 2nd order Butterworth high-pass (cutoff, default 300 Hz: motion and ringing out, the broadband
// spike of a hit stays), the magnitude of X, Y, Z against the threshold. A hit sets the local input
// bit for the hold time (from the last sample over the threshold) and is reported in EMCY_IMPACT
#define IMPACT_G_UNIT           0.1f        // threshold and peak in 0.1 g
#define IMPACT_HOLD_UNIT_MS     10
#define IMPACT_CUTOFF_UNIT_HZ   10
#define IMPACT_CUTOFF_MIN       5           // 50 Hz; and below 0.4 x the sensor's rate

// analog inputs: the node averages its ADC readings and sends them raw in ANALOG, byte 2i / 2i + 1
// local input i, 0 ... 65535, little endian; the hub turns them into temperatures (thermistor)
#define CAN_NODE_ANALOG         4           // analog inputs per node, fits one 8 byte frame
#define CAN_ANALOG_SAMPLE_MS    10          // node: ADC reading period
#define CAN_ANALOG_MS           100         // node: ANALOG period, the average of the readings

// TMC2209 flags: bits 0-1 UART address, bit 2 StealthChop, bits 4-7 microsteps as power of 2 (0 ... 8)
#define TMC_ADDR_MASK           0x03
#define TMC_STEALTH             0x04
#define TMC_MSTEP_SHIFT         4
#define CAN_NODE_TMC            2           // TMC2209 drivers per node
#define TMC_CURRENT_MAX         2000        // mA RMS

// EMCY node -> hub: byte 0 EMCY_*, then
//   EMCY_TMC   byte 1 module index (0 ...), 2 status (TMC_STATUS_* in NodeTmc2209.h),
//              3 driver version (0x21), on a change and every CAN_EMCY_REPEAT_MS
#define EMCY_TMC                0x01
// EMCY_ACCEL byte 1 module index, 2 status (ACCEL_STATUS_*), 3 the device ID read (ADXL345: 0xE5),
//            on a change and every CAN_EMCY_REPEAT_MS
#define EMCY_ACCEL              0x02
// EMCY_IMPACT byte 1 module index, 2-3 the peak (0.1 g), 4-5 impacts since the configuration, at
//            every new impact (the input bit was low)
#define EMCY_IMPACT             0x03
#define ACCEL_STATUS_NONE       0           // not configured yet
#define ACCEL_STATUS_OK         1           // running
#define ACCEL_STATUS_MISSING    2           // wrong or no device ID: not connected, retried every second
#define CAN_EMCY_REPEAT_MS      1000

#define CAN_PIN_NONE            0xFF        // e.g. a stepgen without enable pin

// digital pin flags
#define DPIN_OUTPUT             0x01
#define DPIN_INVERT             0x02
#define DPIN_SAFE_HIGH          0x04        // output level while the hub or LinuxCNC is gone
#define DPIN_MOD_SHIFT          4           // bits 4-5: pin modifier
#define DPIN_MOD_MASK           0x30
#define DPIN_MOD_NONE           0
#define DPIN_MOD_PULLUP         1
#define DPIN_MOD_PULLDOWN       2
#define DPIN_MOD_OPENDRAIN      3

// process data (phase 3): COMMAND hub -> node, STATUS node -> hub
#define CAN_PROCESS_MS          20          // COMMAND / STATUS sent on a change and at least this often
#define CAN_COMMAND_TIMEOUT_MS  100         // node: no COMMAND for this long -> state SAFE
#define CMD_FLAG_SAFE           0x01        // LinuxCNC gone: outputs to their safe state

// joints (step generators on the node), JOINT hub -> node, JOINT FEEDBACK node -> hub:
//   JOINT           byte 0 enable bits (node local joints), 1 sequence, then per joint
//                   a 24-bit signed frequency command in Hz (steps / s), little endian
//   JOINT FEEDBACK  byte 0 sequence of the JOINT answered, 1 enabled joints, then per
//                   joint the low 24 bits of the step count; the hub extends them to 32
//                   bits (a node moves far less than 2^23 steps between two frames)
#define CAN_NODE_JOINTS         2           // joints per node, fits one 8 byte frame
#define CAN_JOINT_REFRESH_MS    3           // hub: JOINT at least this often without LinuxCNC frames
#define CAN_JOINT_TIMEOUT_MS    10          // node: no JOINT for this long -> stop, drivers disabled
#define CAN_NODE_BASE_FREQ      40000       // node step generator thread, max step rate is half of it
#define CAN_FREQ_MAX            8388607     // 24-bit frequency command

static inline void canPutInt24(uint8_t* p, int32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
}

static inline uint32_t canGetUint24(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static inline int32_t canGetInt24(const uint8_t* p)
{
    uint32_t v = canGetUint24(p);
    return (v & 0x800000u) ? (int32_t)(v | 0xFF000000u) : (int32_t)v;
}

// difference of two 24-bit counts, -2^23 ... 2^23 - 1
static inline int32_t canDelta24(uint32_t now, uint32_t before)
{
    uint32_t d = (now - before) & 0xFFFFFFu;
    return (d & 0x800000u) ? (int32_t)(d | 0xFF000000u) : (int32_t)d;
}

#pragma pack(push, 1)

// CONFIG frame (8 bytes)
typedef struct
{
    uint8_t  cmd;                           // CFG_*
    uint8_t  index;                         // module index, or module count for BEGIN / END
    uint8_t  type;                          // MODULE_*; END: checksum low byte
    uint8_t  data[5];                       // END: data[0] checksum high byte
} canConfigFrame_t;

// CONFIG REPLY payload (4 bytes)
typedef struct
{
    uint8_t  cmd;                           // the command answered
    uint8_t  index;
    uint8_t  status;                        // CFG_OK, CFG_ERR_*
    uint8_t  detail;                        // e.g. the pin that was rejected
} canConfigReply_t;

// COMMAND payload (6 bytes; nodes before the safe timeout read the first 3 only)
typedef struct
{
    uint16_t outputs;                       // node local output bits
    uint8_t  flags;                         // CMD_FLAG_*
    uint8_t  reserved;
    uint16_t safeTimeout;                   // s in the safe state, then every output off; 0: never
} canCommand_t;

// outputs whose safe value is on (a hotend fan at 100 %, a digital output safe high) switch off
// after this long in the safe state (LinuxCNC or the hub gone), "Safe Timeout" in config.txt;
// also the node's value until the first COMMAND that carries one
#define CAN_SAFE_TIMEOUT_DEFAULT_S  240

// STATUS payload (2 bytes)
typedef struct
{
    uint16_t inputs;                        // node local input bits
} canStatus_t;

// LSS reply payload (8 bytes)
typedef struct
{
    uint8_t  uuid[6];
    uint8_t  state;                         // NODE_STATE_*
    uint8_t  node;                          // assigned node number, 0 if none
} canLssReply_t;

// HEARTBEAT payload (8 bytes)
typedef struct
{
    uint8_t  state;                         // NODE_STATE_*
    uint8_t  protocol;                      // CAN_PROTOCOL_VERSION
    uint16_t errors;                        // CAN error counter of the node
    uint32_t uptime;                        // ms since boot
} canHeartbeat_t;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(canLssReply_t) == 8, "LSS reply must fit a CAN frame");
static_assert(sizeof(canHeartbeat_t) == 8, "heartbeat must fit a CAN frame");
static_assert(sizeof(canConfigFrame_t) == 8, "config frame must fit a CAN frame");
#endif


// pins travel as one byte: port << 4 | number, port 0 = A ... 5 = F
#define CAN_PIN(port, number)   ((uint8_t)(((port) << 4) | (number)))
#define CAN_PIN_PORT(pin)       ((pin) >> 4)
#define CAN_PIN_NUMBER(pin)     ((pin) & 0x0F)

// "PB_8", "PB8", "pb_8" -> pin byte
static inline bool canParsePin(const char* s, uint8_t* pin)
{
    if (!s || (s[0] != 'P' && s[0] != 'p')) return false;
    char p = s[1];
    if (p >= 'a' && p <= 'f') p = (char)(p - 'a' + 'A');
    if (p < 'A' || p > 'F') return false;
    s += 2;
    if (*s == '_') s++;
    if (*s < '0' || *s > '9') return false;
    int n = 0;
    while (*s >= '0' && *s <= '9') n = n * 10 + (*s++ - '0');
    if (*s || n > 15) return false;
    *pin = CAN_PIN(p - 'A', n);
    return true;
}

// pin byte -> "PB_8"
static inline const char* canPinName(uint8_t pin, char buf[6])
{
    if (pin == CAN_PIN_NONE)
    {
        buf[0] = 'n'; buf[1] = 'o'; buf[2] = 'n'; buf[3] = 'e'; buf[4] = 0;
        return buf;
    }
    int n = CAN_PIN_NUMBER(pin);
    buf[0] = 'P';
    buf[1] = (char)('A' + CAN_PIN_PORT(pin));
    buf[2] = '_';
    if (n >= 10) { buf[3] = '1'; buf[4] = (char)('0' + n - 10); buf[5] = 0; }
    else         { buf[3] = (char)('0' + n); buf[4] = 0; }
    return buf;
}

// END checksum: 16-bit sum over type and data of every module record
static inline uint16_t canConfigChecksum(uint16_t sum, const uint8_t record[6])
{
    for (int i = 0; i < 6; i++) sum = (uint16_t)(sum + record[i]);
    return sum;
}

static inline const char* accelStatusText(uint8_t status)
{
    switch (status)
    {
        case ACCEL_STATUS_NONE:     return "not configured yet";
        case ACCEL_STATUS_OK:       return "ok";
        case ACCEL_STATUS_MISSING:  return "NOT FOUND (wiring, CS / SPI pins?)";
    }
    return "?";
}

static inline const char* canConfigError(uint8_t status)
{
    switch (status)
    {
        case CFG_OK:            return "ok";
        case CFG_ERR_TYPE:      return "unknown module type";
        case CFG_ERR_PIN:       return "pin does not exist on the node";
        case CFG_ERR_RESERVED:  return "pin reserved on the node (CAN / USB)";
        case CFG_ERR_PIN_USED:  return "pin used twice";
        case CFG_ERR_FULL:      return "too many modules";
        case CFG_ERR_SEQUENCE:  return "sequence error";
        case CFG_ERR_CHECKSUM:  return "checksum error";
        case CFG_ERR_BIT:       return "data bit out of range or used twice";
        case CFG_ERR_JOINT:     return "joint out of range or used twice";
        case CFG_ERR_VALUE:     return "setting out of range";
        case CFG_ERR_NOT_ANALOG: return "pin has no ADC input";
        case CFG_ERR_NOT_RGB:   return "pin is no free timer channel for an LED chain";
        case CFG_ERR_NOT_SPI:   return "SCK, MOSI and MISO are not the pins of one SPI";
    }
    return "?";
}


// 48-bit node UUID from the 96-bit STM32 unique ID (FNV-1a 64, lower 48 bits),
// written as 12 hex digits in config.txt
static inline void canUuidFromUid(const uint8_t uid[12], uint8_t uuid[6])
{
    uint64_t h = 0xcbf29ce484222325ULL;
    for (int i = 0; i < 12; i++)
    {
        h ^= uid[i];
        h *= 0x100000001b3ULL;
    }
    for (int i = 0; i < 6; i++)
    {
        uuid[i] = (uint8_t)(h >> (8 * (5 - i)));
    }
}

static inline uint32_t canUuidLow24(const uint8_t uuid[6])
{
    return ((uint32_t)uuid[3] << 16) | ((uint32_t)uuid[4] << 8) | uuid[5];
}

#endif
