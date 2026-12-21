#ifndef CANNODE_H
#define CANNODE_H

#include "CanBus.h"
#include "canProtocol.h"
#include "NodeTmc2209.h"
#include "NodeAdxl345.h"

/***********************************************************************
    CAN node (expansion board, e.g. BTT EBB42):

    phase 1  identifies itself by UUID, takes the node number the hub
             assigns and sends heartbeats
    phase 2  receives its modules from the hub (CONFIG), checks them and
             sets them up, then state RUNNING
    phase 3  digital outputs from COMMAND, digital inputs in STATUS; without
             COMMAND for CAN_COMMAND_TIMEOUT_MS the outputs go to their safe
             state (state SAFE) until the hub is back
    joints   step generators: frequency commands from JOINT, step counts back
             in JOINT FEEDBACK; baseTick() makes the pulses, called by the node
             firmware from a timer interrupt at CAN_NODE_BASE_FREQ
    TMC2209  drivers configured over their UART (NodeTmc2209, bit-banged in
             baseTick), status to the hub in EMCY
    analog   ADC inputs (thermistors), averaged, raw to the hub in ANALOG
    PWM      software PWM outputs in baseTick (fans, heaters), duties from PWM,
             the safe duty while the hub or LinuxCNC is gone
    RGB      WS2812 LED chains (timer + DMA, canIoRgb*), segment colours from
             RGB, off while the hub or LinuxCNC is gone
    accel    ADXL345 accelerometer on SPI (NodeAdxl345), the average of its
             samples every ms in ACCEL, its status in EMCY
    impact   impact detection on the accelerometer's samples (high-pass,
             threshold): a node local input bit in STATUS, EMCY per impact
************************************************************************/

#include "drivers/rgb/rgbColor.h"

#define NODE_STEPBIT            22          // DDS accumulator bit that makes a step, as the Remora stepgen

// the module record as received (type + 5 data bytes)
typedef struct
{
    uint8_t  type;              // MODULE_*
    uint8_t  pin;               // CAN_PIN; stepgen: step pin; TMC2209: UART pin
    uint8_t  flags;             // DPIN_*; TMC2209: TMC_*; PWM: safe duty %
    uint8_t  bit;               // local data bit; stepgen: local joint; TMC2209: current / 10 mA; analog, PWM: local index
    uint8_t  dirPin;            // stepgen: direction pin; TMC2209: Rsense mOhm; PWM: period low byte
    uint8_t  enablePin;         // stepgen: enable pin (active low), CAN_PIN_NONE: none; TMC2209: stall threshold;
                                // PWM: period high byte
} canNodeModule_t;

// a software PWM output, shared with the base thread interrupt like a joint
typedef struct
{
    volatile bool     active;
    uint8_t           pin;
    uint16_t          period;           // base ticks
    volatile uint16_t onTicks;          // high ticks per period (main loop)
    uint16_t          counter;          // interrupt
    bool              high;             // interrupt
    uint8_t           safeDuty;         // % while the hub / LinuxCNC is gone
    uint16_t          duty;             // last commanded, 0 ... CAN_PWM_FULL
} canNodePwm_t;

// an LED chain: the RGB segments on one pin
typedef struct
{
    uint8_t  pin;
    uint8_t  order;                     // rgbColor.h
    uint8_t  leds;                      // max(first + LEDs) of its segments
    bool     dirty;                     // send again (colour or safe state changed, send failed)
    uint32_t lastSend;                  // ms
    uint8_t  bytes[RGB_MAX_LEDS * RGB_MAX_BYTES];
} canNodeRgbChain_t;

typedef struct
{
    uint8_t  chain;
    uint8_t  first;                     // 0 based
    uint8_t  count;
    uint32_t color;                     // 0xRRGGBB, last commanded
} canNodeRgbSegment_t;

// a step generator, the base thread interrupt (baseTick) and the main loop share it
typedef struct
{
    volatile bool     active;
    uint8_t           stepPin;
    uint8_t           dirPin;
    uint8_t           enablePin;
    bool              enabled;          // driver enabled (main loop)
    volatile int32_t  addValue;         // DDS add value per tick, 0: stopped
    uint32_t          accumulator;      // DDS accumulator (interrupt)
    volatile int32_t  count;            // position in steps (interrupt)
    bool              stepHigh;         // step pin high since the last tick (interrupt)
    bool              forward;          // level of the direction pin (interrupt)
} canNodeJoint_t;

// a position-target motor for slow links: main loop ramps velocity toward targetSteps,
// baseTick() emits pulses via DDS and stops immediately when targetSteps is reached.
typedef struct
{
    volatile bool     active;
    uint8_t           stepPin;
    uint8_t           dirPin;
    uint8_t           enablePin;
    bool              dirInvert;
    bool              enableHigh;
    bool              enabled;
    volatile bool     moving;
    bool              onInput;
    uint8_t           stopInputBit;     // 0..15 or POS_STOP_IN_NONE
    bool              stopLevel;
    volatile int32_t  targetSteps;
    volatile int32_t  count;            // actual position in steps (interrupt)
    float             curSpeed;         // signed steps/s (main loop)
    float             maxSpeed;         // unsigned steps/s
    float             accel;            // unsigned steps/s^2 (0 = instant)
    volatile int32_t  addValue;         // DDS add value per tick (interrupt)
    uint32_t          accumulator;      // DDS accumulator (interrupt)
    bool              stepHigh;         // interrupt
    bool              forward;          // interrupt
    uint32_t          lastStatus;       // ms
    bool              statusDirty;
} canNodePosMotor_t;

class CanNode
{
    private:

        CanBus*     can;
        uint8_t     uuid[6];
        uint8_t     node;           // 0: no number assigned yet
        uint8_t     state;          // NODE_STATE_*
        uint32_t    now;
        uint32_t    lastHeartbeat;

        // configuration: active modules, and the ones being received
        canNodeModule_t modules[CAN_MODULES_MAX];
        uint8_t     moduleCount;
        canNodeModule_t pending[CAN_MODULES_MAX];
        uint8_t     pendingCount;
        uint8_t     expectedCount;
        uint16_t    checksum;
        bool        receiving;      // between BEGIN and END

        // process data
        uint16_t    outputs;        // from the last COMMAND
        bool        safe;           // LinuxCNC gone (COMMAND flag) or hub gone (timeout)
        uint32_t    safeSince;      // ms, safe state entered
        bool        safeExpired;    // safeTimeout over: every output off, not its safe value
        uint16_t    safeTimeout;    // s, from COMMAND; 0: the safe values stay
        uint16_t    inputs;         // last sent in STATUS
        uint32_t    lastCommand;
        uint32_t    lastStatus;
        uint32_t    lastStatusTry;
        uint32_t    commandCount;   // COMMAND frames since the configuration (debug)

        // joints
        canNodeJoint_t joints[CAN_NODE_JOINTS];
        uint8_t     jointCount;     // local joints 0 ... jointCount - 1 in JOINT frames
        int64_t     frequencyScale; // DDS add value per Hz, 32.32 fixed point
        uint32_t    lastJoint;      // ms, last JOINT frame
        bool        jointsStopped;  // JOINT timeout, reported once
        uint32_t    jointFrames;    // JOINT frames since the configuration (debug)

        // TMC2209 drivers, tmc[i] is module tmcModule[i]
        NodeTmc2209 tmc[CAN_NODE_TMC];
        volatile uint8_t tmcCount;
        uint8_t     tmcModule[CAN_NODE_TMC];
        uint32_t    lastEmcy[CAN_NODE_TMC];

        // analog inputs, local index i on analogPin[i]
        uint8_t     analogCount;    // local inputs 0 ... analogCount - 1 in ANALOG
        uint8_t     analogPin[CAN_NODE_ANALOG];
        uint32_t    analogSum[CAN_NODE_ANALOG];
        uint16_t    analogValue[CAN_NODE_ANALOG];   // last average sent
        uint16_t    analogSamples;
        uint32_t    lastAnalogSample;
        uint32_t    lastAnalog;

        // PWM outputs, local index i
        canNodePwm_t pwm[CAN_NODE_PWM];
        uint8_t     pwmCount;       // local outputs 0 ... pwmCount - 1 in PWM
        uint32_t    pwmFrames;      // PWM frames since the configuration (debug)

        // RGB LED chains and their segments (local segment i)
        canNodeRgbChain_t   rgbChain[CAN_NODE_RGB_CHAINS];
        uint8_t     rgbChainCount;
        canNodeRgbSegment_t rgbSeg[CAN_NODE_RGB];
        uint8_t     rgbCount;       // local segments 0 ... rgbCount - 1 in RGB
        bool        rgbSafe;        // safe state of the last transfer
        uint32_t    rgbFrames;      // RGB frames since the configuration (debug)

        // accelerometer, module accelModule
        NodeAdxl345 accel;
        uint8_t     accelModule;
        uint32_t    lastAccel;      // ms, last ACCEL frame
        uint32_t    lastAccelEmcy;
        uint32_t    accelFrames;    // ACCEL frames since the configuration (debug)
        bool        impactOn;
        uint8_t     impactModule;
        uint8_t     impactBit;      // node local input bit

        // position-target motors (slow links)
        canNodePosMotor_t posMotors[CAN_NODE_POS_MOTORS];
        uint8_t     posMotorCount;
        uint32_t    lastPosTick;    // ms

        bool sendLssReply(void);
        void sendHeartbeat(void);
        void sendConfigReply(uint8_t cmd, uint8_t index, uint8_t status, uint8_t detail);
        void sendStatus(uint16_t inputs);
        void handleLss(const canFrame_t& frame);
        void handleConfig(const canFrame_t& frame);
        void handleCommand(const canFrame_t& frame);
        void handleJoint(const canFrame_t& frame);
        void handlePosCmd(const canFrame_t& frame);
        void sendPosStatus(int i);
        void servicePosMotors(void);
        void stopPosMotors(void);
        void setPosMotorEnable(canNodePosMotor_t& m, bool enabled);
        void sendJointFeedback(uint8_t seq);
        bool sendTmcStatus(int i);
        void serviceTmc(void);
        void serviceAnalog(void);
        void handlePwm(const canFrame_t& frame);
        void writePwm(void);
        void handleRgb(const canFrame_t& frame);
        void serviceRgb(void);
        bool sendAccelStatus(void);
        void sendImpact(void);
        void serviceAccel(void);
        void setJointEnable(canNodeJoint_t& j, bool enabled);
        void stopJoints(void);
        uint8_t checkModule(const canFrame_t& frame, canNodeModule_t& m);
        void applyConfig(void);
        void releaseModules(void);
        void writeOutputs(void);
        void setSafe(bool safe);    // starts the safe timeout on the way into the safe state
        void serviceSafeTimeout(void);
        uint16_t readInputs(void);

    public:

        void printOutputs(const char* why);         // debug: output bits and the pin levels

        CanNode(CanBus* can, uint32_t baseFreq = CAN_NODE_BASE_FREQ);

        void service(uint32_t now);
        void baseTick(void);                        // step pulses, from the base thread interrupt
        const uint8_t* getUuid(void) { return this->uuid; }
        uint8_t getNode(void) { return this->node; }
        uint8_t getState(void) { return this->state; }
        uint8_t getModuleCount(void) { return this->moduleCount; }
        uint16_t getOutputs(void) { return this->outputs; }
        uint16_t getInputs(void) { return this->inputs; }
        uint32_t getCommandCount(void) { return this->commandCount; }
        uint8_t getJointCount(void) { return this->jointCount; }
        int32_t getJointPosition(int joint) { return this->joints[joint].count; }
        bool getJointEnabled(int joint) { return this->joints[joint].enabled; }
        uint32_t getJointFrames(void) { return this->jointFrames; }
        uint8_t getPosMotorCount(void) { return this->posMotorCount; }
        int32_t getPosMotorPosition(int i) { return this->posMotors[i].count; }
        bool getPosMotorMoving(int i) { return this->posMotors[i].moving; }
        bool getPosMotorOnInput(int i) { return this->posMotors[i].onInput; }
        uint8_t getTmcCount(void) { return this->tmcCount; }
        NodeTmc2209& getTmc(int i) { return this->tmc[i]; }
        uint8_t getAnalogCount(void) { return this->analogCount; }
        uint8_t getAnalogPin(int i) { return this->analogPin[i]; }
        uint16_t getAnalogValue(int i) { return this->analogValue[i]; }
        uint8_t getPwmCount(void) { return this->pwmCount; }
        uint8_t getPwmPin(int i) { return this->pwm[i].pin; }
        uint16_t getPwmOnTicks(int i) { return this->pwm[i].onTicks; }
        uint16_t getPwmPeriod(int i) { return this->pwm[i].period; }
        uint32_t getPwmFrames(void) { return this->pwmFrames; }
        bool getSafeExpired(void) { return this->safeExpired; }
        uint16_t getSafeTimeout(void) { return this->safeTimeout; }
        uint8_t getRgbCount(void) { return this->rgbCount; }
        uint8_t getRgbChainCount(void) { return this->rgbChainCount; }
        uint32_t getRgbColor(int i) { return this->rgbSeg[i].color; }
        uint32_t getRgbFrames(void) { return this->rgbFrames; }
        NodeAdxl345& getAccel(void) { return this->accel; }
        uint32_t getAccelFrames(void) { return this->accelFrames; }
        bool getImpactOn(void) { return this->impactOn; }
};

#endif
