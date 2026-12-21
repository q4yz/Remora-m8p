// The hub / standalone Remora program. CAN expansion nodes (REMORA_CAN_NODE, e.g. the EBB42)
// have their own main() in node/, AMS nodes (REMORA_AMS_NODE) in ams/.
#if !defined(REMORA_CAN_NODE) && !defined(REMORA_AMS_NODE)


/*
Remora PRU firmware for LinuxCNC
Copyright (C) 2021  Scott Alford (scotta)

This program is free software; you can redistribute it and/or
modify it under the terms of the GNU General Public License version 2
of the License.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program; if not, write to the Free Software
Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
*/

// MBED includes
#include "mbed.h"
#include <cstdio>
#include <cerrno>
#include <string> 
#include "FATFileSystem.h"
#include "crumb.h"

#include "configuration.h"                  // with the board's board.h and its family's family.h

#ifdef BOARD_SD_SDIO
#include "SDIOBlockDevice.h"
#else
#include "SDBlockDevice.h"
#endif

#include "remora.h"

#include "sdBus.h"
#ifdef SD_UPLOAD
#include "sdUpload.h"
#endif

// libraries
#include "ArduinoJson.h"

// drivers
#include "RemoraComms.h"
#include "pin.h"
#include "softPwm.h"

// threads
#include "irqHandlers.h"
#include "interrupt.h"
#include "pruThread.h"
#include "createThreads.h"

// modules
#include "module.h"
#include "commsMonitor.h"
#include "mcuTemp.h"
#include "modules/probeLatch/probeLatch.h"
#include "blink.h"
#include "debug.h"
#include "digitalPin.h"
#include "encoder.h"
#include "eStop.h"
#include "hardwarePwm.h"
#include "mcp4451.h"
#include "motorPower.h"
#include "pwm.h"
#include "rcservo.h"
#include "resetPin.h"
#include "rgb.h"
#include "stepgen.h"
#include "stepgenInterrupt.h"

#if defined(BOARD_CAN) && defined(REMORA_HAS_CAN)
// CAN expansion boards (CAN_PROTOCOL.md), this board is the hub
#define CAN_HUB
#include "CanHub.h"
#endif
#include "switch.h"
#include "analogIn.h"
#include "temperature.h"
#include "tmc.h"
#include "qei.h"

/***********************************************************************
*                STRUCTURES AND GLOBAL VARIABLES                       *
************************************************************************/

// state machine
enum State {
    ST_SETUP = 0,
    ST_START,
    ST_IDLE,
    ST_RUNNING,
    ST_STOP,
    ST_RESET,
    ST_WDRESET
};

uint8_t resetCnt;
uint32_t base_freq = PRU_BASEFREQ;
uint32_t servo_freq = PRU_SERVOFREQ;

// boolean
volatile bool PRUreset;
bool configError = false;
bool threadsRunning = false;
bool configFound = false;           // config.txt as read at boot, reported to remora-upload --sync
bool sdCardError = false;           // the SD card could not be mounted at boot (not FAT, GPT, exFAT ...)
static bool softwareReset = false;  // this boot followed NVIC_SystemReset() (SD upload): the card was not power-cycled

#define SD_MOUNT_ATTEMPTS   7               // mount/read tries at boot (backoff 0.25, 0.5, 1, 2, 4, 8 s)
#define SD_MOUNT_RETRY_US   250000          // initial pause before attempt 2, doubles each retry
uint32_t configSize = 0;
uint32_t configCrc = 0;

// pointers to objects with global scope
pruThread* servoThread;
pruThread* baseThread;
pruThread* commsThread;

// unions for RX and TX data
//volatile rxData_t spiRxBuffer1;  // this buffer is used to check for valid data before moving it to rxData
//volatile rxData_t spiRxBuffer2;  // this buffer is used to check for valid data before moving it to rxData
volatile rxData_t rxData;
volatile txData_t txData;

// pointers to data
volatile rxData_t*  ptrRxData = &rxData;
volatile txData_t*  ptrTxData = &txData;
volatile int32_t* ptrTxHeader;  
volatile bool*    ptrPRUreset;
volatile int32_t* ptrJointFreqCmd[JOINTS];
volatile int32_t* ptrJointFeedback[JOINTS];
volatile uint8_t* ptrJointEnable;
volatile float*   ptrSetPoint[VARIABLES];
volatile float*   ptrProcessVariable[VARIABLES];
volatile uint16_t* ptrInputs;
volatile uint16_t* ptrOutputs;


/***********************************************************************
        OBJECTS etc                                           
************************************************************************/

// SD card access and Remora communication protocol, the pins from the board's board.h
#ifdef BOARD_SD_SDIO
SDIOBlockDevice blockDevice;
#else
SDBlockDevice blockDevice(BOARD_SD_SPI_PINS);       // mosi, miso, sclk, cs
#endif
RemoraComms* comms = new RemoraComms(ptrRxData, ptrTxData BOARD_LINK_SPI);

// Watchdog
Watchdog& watchdog = Watchdog::get_instance();

// Json configuration file stuff
FATFileSystem fileSystem("fs");
FILE *jsonFile;
string strJson;
DynamicJsonDocument doc(JSON_BUFF_SIZE);
JsonObject thread;
JsonObject module;

#ifdef SD_UPLOAD
void stopThreads()
{
    if (threadsRunning)
    {
        baseThread->stopThread();
        servoThread->stopThread();
        threadsRunning = false;
    }
}

SDUpload sdUpload(comms, &fileSystem, &blockDevice, ptrTxData, stopThreads);
#endif

/***********************************************************************
        INTERRUPT HANDLERS - add NVIC_SetVector etc to setup()
************************************************************************/

// Add these to /thread/irqHandlers.h in the TARGET_target


/***********************************************************************
        ROUTINES
************************************************************************/

// Release the card after a failed mount, so the next try starts it from scratch. A failed mount
// leaves the volume registered (a second mount() is -EINVAL, a fopen() starts the card again and,
// on the SDIO boards, can hang for good before the watchdog runs); unmount() frees it. On SDIO the
// block device's deinit() does nothing after a failed init, SD_DeInit() puts the HAL handle back
// to RESET: the next HAL_SD_Init() runs the full power-up and CMD0 sequence again.
static void sdReleaseAfterFail()
{
    fileSystem.unmount();
    blockDevice.deinit();
#ifdef BOARD_SD_SDIO
    SD_DeInit();
#endif
}


void readJsonConfig()
{
    printf("1. Reading json configuration file\n");

    for (int attempt = 1; attempt <= SD_MOUNT_ATTEMPTS; attempt++)
    {
        if (attempt > 1)
        {
            sdReleaseAfterFail();
            uint32_t delayMs = (SD_MOUNT_RETRY_US / 1000u) << (attempt - 2);
            for (uint32_t ms = 0; ms < delayMs; ms++)
            {
                wait_us(1000);
            }
        }

        // Try to mount the filesystem. After a software reset (an SD upload restarts the board) the card
        // was not power-cycled and the first try can fail: try again a few times
        printf("Mounting the filesystem... ");
        fflush(stdout);

        int err = fileSystem.mount(&blockDevice);
        printf("%s\n", (err ? "Fail :(" : "OK"));
        if (err)
        {
            if (attempt < SD_MOUNT_ATTEMPTS)
            {
                printf("SD mount failed (%d), resetting card and retrying (%d/%d)...\n",
                       err, attempt, SD_MOUNT_ATTEMPTS);
                fflush(stdout);
                continue;
            }
            // reported to remora-upload over SPI, the board keeps running without modules
            if (softwareReset)
                printf("ERROR: SD card not readable after a software reset (%d): power-cycle the board\n", err);
            else
                printf("ERROR: SD card not readable (%d): format it FAT32 with an MBR partition table\n", err);
            sdCardError = true;
            configError = true;
            sdReleaseAfterFail();
            fflush(stdout);
            // no fopen(): it would start the card again, and on SDIO that can hang before the SPI link
            // and the watchdog are up, the host then reads only 0xFF
            return;
        }

        // Open the config file
        printf("Opening \"/fs/config.txt\"... ");
        fflush(stdout);
        jsonFile = fopen("/fs/config.txt", "r");
        printf("%s\n", (!jsonFile ? "Fail :(" : "OK"));

        if (!jsonFile)
        {
            // keep going without modules so a config file can still be uploaded over SPI
            configError = true;
            return;
        }

        fseek(jsonFile, 0, SEEK_END);
        int32_t length = ftell(jsonFile);
        fseek(jsonFile, 0, SEEK_SET);

        printf("Json config file lenght = %ld\n", (long)length);

        strJson.clear();
        if (length > 0) strJson.reserve((size_t)length + 1);
        configFound = false;
        configSize = 0;
        configCrc = 0;

        int c;
        while ((c = fgetc(jsonFile)) != EOF)
        {
            strJson.push_back((char)c);
#ifdef SD_UPLOAD
            uint8_t b = (uint8_t)c;
            configCrc = SDUpload::crc32(configCrc, &b, 1);
            configSize++;
#endif
        }

        bool fErr = ferror(jsonFile) != 0;
        bool readErr = fErr || length < 0 || (int32_t)strJson.size() != length;

        printf("\rClosing \"/fs/config.txt\"... ");
        fflush(stdout);
        fclose(jsonFile);
        jsonFile = nullptr;

        if (!readErr)
        {
            configFound = true;
            return;
        }

        printf("\nSD card read failed (got %u of %ld bytes, ferror=%d)",
               (unsigned)strJson.size(), (long)length, fErr ? 1 : 0);
        if (attempt < SD_MOUNT_ATTEMPTS)
        {
            printf(", resetting card and retrying (%d/%d)...\n", attempt, SD_MOUNT_ATTEMPTS);
            fflush(stdout);
            continue;
        }
        printf(": giving up\n");
        strJson.clear();
        configFound = false;
        configSize = 0;
        configCrc = 0;
        sdCardError = true;
        configError = true;
        sdReleaseAfterFail();
        fflush(stdout);
        return;
    }
}


void setup()
{
    printf("\n2. Setting up DMA and threads\n");

#ifdef BOARD_SD_RELEASE
    // the SD card is not used after config.txt is read (board.h says why on this board)
    blockDevice.deinit();
    sdBusRelease();
#endif

    // initialise the Remora comms 
    comms->init();
    comms->start();
}


// Pin names as the STM32 Pin class parses them ("PA_2", "PC_15"). A module with any other pin name
// would run with an unconfigured pin and hard fault once the threads start, a boot loop in which
// config.txt can no longer be replaced over SPI.
#ifdef CONFIG_PIN_LAST_PORT
// Pins the board itself uses (board.h, BOARD_RESERVED_PINS): a module on one of them would make
// the MCU drive a line another driver already drives, or break the firmware's own link and console.
struct reservedPin_t { const char* pin; const char* use; };
static const reservedPin_t reservedPins[] = {
#ifdef BOARD_RESERVED_PINS
    BOARD_RESERVED_PINS
#endif
    { nullptr, nullptr }
};

static const char* reservedPinUse(const char* pin)
{
    for (const reservedPin_t* r = reservedPins; r->pin; r++)
    {
        if (!strcmp(pin, r->pin)) return r->use;
    }
    return nullptr;
}

static bool validPinName(const char* pin)
{
    if (pin[0] != 'P' || pin[1] < 'A' || pin[1] > CONFIG_PIN_LAST_PORT || pin[2] != '_') return false;
    if (pin[3] < '0' || pin[3] > '9') return false;
    if (pin[4] == '\0') return true;
    if (pin[4] < '0' || pin[4] > '9' || pin[5] != '\0') return false;
    return (pin[3] - '0') * 10 + (pin[4] - '0') <= 15;
}

// every string value of a key with "pin" in its name, also in nested objects (Thermistor)
static bool checkModulePins(JsonObject obj, const char* comment)
{
    bool ok = true;

    for (JsonPair kv : obj)
    {
        const char* key = kv.key().c_str();

        if (kv.value().is<JsonObject>())
        {
            ok &= checkModulePins(kv.value().as<JsonObject>(), comment);
        }
        else if (kv.value().is<const char*>() && (strstr(key, "Pin") || strstr(key, "pin")))
        {
            const char* pin = kv.value().as<const char*>();
            const char* use;
            if (!validPinName(pin))
            {
                printf("ERROR: module \"%s\": \"%s\": \"%s\" is not a pin name like \"PA_2\"\n", comment, key, pin);
                ok = false;
            }
            else if ((use = reservedPinUse(pin)) != nullptr)
            {
                printf("ERROR: module \"%s\": \"%s\": %s is used by the board: %s\n", comment, key, pin, use);
                ok = false;
            }
        }
    }
    return ok;
}
#endif

static void checkConfigPins()
{
#ifdef CONFIG_PIN_LAST_PORT
    bool ok = true;
    JsonArray Modules = doc["Modules"];

    for (JsonArray::iterator it=Modules.begin(); it!=Modules.end(); ++it)
    {
        JsonObject m = *it;
        ok &= checkModulePins(m, m["Comment"] | "?");
    }

    if (!ok)
    {
        // like a missing config.txt: no modules, the SPI link stays up for a corrected upload
        printf("ERROR: invalid pin name(s) in config.txt, no modules loaded\n");
        configError = true;
    }
#endif
}


void deserialiseJSON()
{
    printf("\n3. Parsing json configuration file\n");

    const char *json = strJson.c_str();

    // parse the json configuration file
    DeserializationError error = deserializeJson(doc, json);

    printf("Config deserialisation - ");

    switch (error.code())
    {
        case DeserializationError::Ok:
            printf("Deserialization succeeded\n");
            break;
        case DeserializationError::InvalidInput:
            printf("Invalid input!\n");
            configError = true;
            break;
        case DeserializationError::NoMemory:
            printf("Not enough memory\n");
            configError = true;
            break;
        default:
            printf("Deserialization failed\n");
            configError = true;
            break;
    }

    if (!configError) checkConfigPins();
}


#ifdef CAN_HUB
CanBus* canBus = nullptr;
CanHub* canHub = nullptr;

void configCan()
{
    // optional: "CAN": { "Bitrate": 1000000, "Nodes": [ { "UUID": "...", "Node": 1, "Comment": "..." } ] }
    if (configError || !doc.containsKey("CAN")) return;

    printf("\n4b. Config CAN\n");

    JsonObject cfg = doc["CAN"];
    uint32_t bitrate = cfg["Bitrate"] | 1000000;

    // the board's CAN controller (board.h: BOARD_CAN), made by its family's driver
    canBus = canBusCreate(bitrate);
    if (!canBus || !canBus->start()) return;

    canHub = new CanHub(canBus);

    // data bits of the hub's own Digital Pin modules and joints of its Stepgen modules, the nodes must not use them
    uint16_t localOutputs = 0, localInputs = 0;
    uint8_t localJoints = 0, localVariables = 0, localSetPoints = 0;
    JsonArray local = doc["Modules"];
    for (JsonArray::iterator it = local.begin(); it != local.end(); ++it)
    {
        JsonObject m = *it;
        int pv = m["PV[i]"] | -1;
        if (pv >= 0 && pv < VARIABLES) localVariables |= (uint8_t)(1u << pv);
        int sp = m["SP[i]"] | -1, periodSp = m["Period SP[i]"] | -1;
        if (sp >= 0 && sp < VARIABLES) localSetPoints |= (uint8_t)(1u << sp);
        JsonArray segments = m["Segments"];         // RGB: a set point per segment
        for (JsonArray::iterator st = segments.begin(); st != segments.end(); ++st)
        {
            int ssp = (*st)["SP[i]"] | -1;
            if (ssp >= 0 && ssp < VARIABLES) localSetPoints |= (uint8_t)(1u << ssp);
        }
        if (periodSp >= 0 && periodSp < VARIABLES && !strcmp(m["Variable Freq"] | "", "True"))
        {
            localSetPoints |= (uint8_t)(1u << periodSp);
        }
        if (!strcmp(m["Type"] | "", "Stepgen"))
        {
            int joint = m["Joint Number"] | -1;
            if (joint >= 0 && joint < JOINTS) localJoints |= (uint8_t)(1u << joint);
            continue;
        }
        if (strcmp(m["Type"] | "", "Digital Pin")) continue;
        int bit = m["Data Bit"] | -1;
        if (bit < 0 || bit > 15) continue;
        if (!strcmp(m["Mode"] | "", "Output")) localOutputs |= (uint16_t)(1u << bit);
        else localInputs |= (uint16_t)(1u << bit);
    }
    canHub->reserveBits(localOutputs, localInputs);
    canHub->reserveJoints(localJoints);
    canHub->reserveVariables(localVariables);
    canHub->reserveSetPoints(localSetPoints);

    // LinuxCNC input bit: 1 while all mandatory nodes run, goes into the E-stop chain in HAL
    if (cfg.containsKey("Status Bit")) canHub->setStatusBit(cfg["Status Bit"] | -1);

    JsonArray nodes = cfg["Nodes"];
    for (JsonArray::iterator it = nodes.begin(); it != nodes.end(); ++it)
    {
        JsonObject n = *it;
        int number = n["Node"] | 0;
        bool mandatory = strcmp(n["Mandatory"] | "True", "False") != 0;       // default: mandatory
        if (!canHub->addNode(n["UUID"] | "", number, n["Comment"] | "", mandatory)) continue;
        canHub->setSafeTimeout(number, n["Safe Timeout"] | (doc["Safe Timeout"] | SAFE_TIMEOUT_DEFAULT_S));

        // the node's modules, same keys as the local modules
        JsonArray modules = n["Modules"];
        for (JsonArray::iterator mt = modules.begin(); mt != modules.end(); ++mt)
        {
            JsonObject m = *mt;
            const char* type = m["Type"] | "";

            if (!strcmp(type, "Digital Pin"))
            {
                const char* modifier = m["Modifier"] | "None";
                uint8_t mod = DPIN_MOD_NONE;
                if (!strcmp(modifier, "Pull Up")) mod = DPIN_MOD_PULLUP;
                else if (!strcmp(modifier, "Pull Down")) mod = DPIN_MOD_PULLDOWN;
                else if (!strcmp(modifier, "Open Drain")) mod = DPIN_MOD_OPENDRAIN;

                canHub->addDigitalPin(number, m["Pin"] | "", !strcmp(m["Mode"] | "", "Output"),
                                      !strcmp(m["Invert"] | "False", "True"), mod,
                                      !strcmp(m["Safe State"] | "Low", "High"),
                                      !strcmp(m["Lost State"] | "Low", "High"),
                                      m["Data Bit"] | -1);
            }
            else if (!strcmp(type, "Stepgen"))
            {
                canHub->addStepgen(number, m["Joint Number"] | -1, m["Step Pin"] | "", m["Direction Pin"] | "",
                                   m["Enable Pin"] | "");
            }
            else if (!strcmp(type, "Temperature") && !strcmp(m["Sensor"] | "", "Thermistor"))
            {
                JsonObject t = m["Thermistor"];
                canHub->addThermistor(number, t["Pin"] | "", m["PV[i]"] | -1, t["beta"] | 0.0f, t["r0"] | 0.0f,
                                      t["t0"] | 25.0f, t["Pullup"] | 4700.0f);
            }
            else if (!strcmp(type, "Temperature"))
            {
                printf("CAN: node %d: Temperature \"Sensor\" '%s' is not supported on nodes, only \"Thermistor\"\n",
                       number, m["Sensor"] | "");
            }
            else if (!strcmp(type, "PWM"))
            {
                // software PWM on the node; "Hardware PWM" / "Variable Freq" are not supported there
                int pwmMax = m["PWM Max"] | 0;
                canHub->addPwm(number, m["PWM Pin"] | "", m["SP[i]"] | -1, pwmMax ? pwmMax : 255,
                               m["Period us"] | 10000, (int)(m["Safe Duty"] | 0.0f));
            }
            else if (!strcmp(type, "RGB"))
            {
                // a set point per segment, the whole chain without "Segments"
                const char* pin = m["Pin"] | "";
                int leds = m["Chain Count"] | 1;
                const char* order = m["Color Order"] | "GRB";
                JsonArray segments = m["Segments"];
                if (segments.size() == 0) canHub->addRgb(number, pin, m["SP[i]"] | -1, 1, leds, leds, order);
                for (JsonArray::iterator st = segments.begin(); st != segments.end(); ++st)
                {
                    JsonObject seg = *st;
                    canHub->addRgb(number, pin, seg["SP[i]"] | -1, seg["First"] | 1, seg["Count"] | 1, leds, order);
                }
            }
            else if (!strcmp(type, "ADXL345"))
            {
                // accelerometer, SPI pins default to the EBB42 / SB2209 ones; mm/s^2 into the PVs
                bool ok = canHub->addAdxl345(number, m["CS Pin"] | "", m["SCK Pin"] | "", m["MOSI Pin"] | "",
                                             m["MISO Pin"] | "", m["X PV[i]"] | -1, m["Y PV[i]"] | -1,
                                             m["Z PV[i]"] | -1, m["Axes Map"] | "x,y,z", m["Range"] | 16,
                                             m["Rate"] | 3200);
                // impact detection on the node: an input bit for the E-stop chain
                if (ok && !m.containsKey("Impact Bit") && (m["X PV[i]"] | -1) < 0 && (m["Y PV[i]"] | -1) < 0 &&
                    (m["Z PV[i]"] | -1) < 0)
                {
                    printf("CAN: node %d: ADXL345 without \"X PV[i]\", \"Y PV[i]\", \"Z PV[i]\" or \"Impact Bit\": "
                           "nothing reaches LinuxCNC\n", number);
                }
                if (ok && m.containsKey("Impact Bit"))
                {
                    canHub->addImpact(number, m["Impact Bit"] | -1, m["Impact Threshold"] | 3.0f,
                                      m["Impact Hold ms"] | 200, m["Impact Cutoff Hz"] | 300,
                                      m["Impact Peak PV[i]"] | -1);
                }
            }
            else if (!strcmp(type, "TMC2209"))
            {
                canHub->addTmc2209(number, m["RX pin"] | "", m["RSense"] | 0.11f, m["Address"] | 0, m["Current"] | 0,
                                   m["Microsteps"] | 0, !strcmp(m["Stealth chop"] | "off", "on"),
                                   m["Stall sensitivity"] | 0);
            }
            else
            {
                printf("CAN: node %d: module type '%s' is not supported on nodes yet\n", number, type);
            }
        }
    }
}

// remote digital inputs into the LinuxCNC input bits; the servo thread changes the local
// bits in the same word, so the read-modify-write runs with the interrupts off
static void canMergeInputs()
{
    uint16_t mask = canHub->inputMask();
    if (!mask) return;
    uint16_t values = canHub->inputValues() & mask;

    __disable_irq();
    txData.inputs = (uint16_t)((txData.inputs & ~mask) | values);
    __enable_irq();
}
#endif

void configThreads()
{
    if (configError) return;

    printf("\n4. Config threads\n");

    JsonArray Threads = doc["Threads"];

    // create objects from json data
    for (JsonArray::iterator it=Threads.begin(); it!=Threads.end(); ++it)
    {
        thread = *it;
        
        const char* configor = thread["Thread"] | "";
        uint32_t    freq = thread["Frequency"] | 0u;

        if (freq == 0) continue;

        if (!strcmp(configor,"Base"))
        {
            base_freq = freq;
            printf("Setting BASE thread frequency to %d\n", base_freq);
        }
        else if (!strcmp(configor,"Servo"))
        {
            servo_freq = freq;
            printf("Setting SERVO thread frequency to %d\n", servo_freq);
        }
    }
}


void loadModules()
{
    if (configError) return;

    printf("\n5. Loading modules\n");

    // SPI communication monitoring
    servoThread->registerModule(comms);

    // outputs go to their safe state while there is no SPI data from LinuxCNC, after "Safe Timeout"
    // seconds (default 4 min, 0: never) every output whose safe value is on goes off
    int timeout = doc["Safe Timeout"] | SAFE_TIMEOUT_DEFAULT_S;
    safeTimeout = timeout > 0 ? (uint32_t)timeout : 0;
    if (safeTimeout) printf("Safe Timeout %lu s: outputs off after that long without LinuxCNC\n", (unsigned long)safeTimeout);
    else printf("Safe Timeout 0: outputs keep their safe value without LinuxCNC\n");
    servoThread->registerModule(new CommsMonitor(comms));

    // the Stepgen modules on the event driven step generation where the board family has a step timer
    // (default), "Step Generator": "Base Thread" keeps them on the base thread DDS
    const char* stepGenerator = doc["Step Generator"] | "Interrupt";
    stepgenInterrupt = strcmp(stepGenerator, "Base Thread") != 0 && stepgenInterruptSupported();
    if (!stepgenInterrupt && doc.containsKey("Step Generator") && !strcmp(stepGenerator, "Interrupt"))
    {
        printf("Step Generator Interrupt is not supported on this board, Stepgen modules in the base thread\n");
    }
    printf("Step Generator: %s\n", stepgenInterrupt ? "Interrupt" : "Base Thread");

    // MCU over temperature shutdown, always on (an "MCU Temperature" module only adds the report)
    startMcuTempGuard();

    JsonArray Modules = doc["Modules"];

    // create objects from json data
    for (JsonArray::iterator it=Modules.begin(); it!=Modules.end(); ++it)
    {
        module = *it;
        
        const char* thread = module["Thread"] | "";
        const char* type = module["Type"] | "";

        if (!strcmp(thread,"Base"))
        {
            printf("\nBase thread object\n");

            if (!strcmp(type,"Stepgen"))
            {
                createStepgen();
            }
            else if (!strcmp(type,"Encoder"))
            {
                createEncoder();
            }
            else if (!strcmp(type,"RCServo"))
            {
                createRCServo();
            }
            else if (!strcmp(type,"Probe Latch"))
            {
                createProbeLatch();
            }
        }
        else if (!strcmp(thread,"Servo"))
        {
            printf("\nServo thread object\n");

            if (!strcmp(type, "eStop"))
            {
                createEStop();
            }
            else if (!strcmp(type, "Reset Pin"))
            {
                createResetPin();
            }
            else if (!strcmp(type, "Blink"))
            {
                createBlink();
            }
            else if (!strcmp(type,"Digital Pin"))
            {
                createDigitalPin();
            }
            else if (!strcmp(type,"PWM"))
            {
                createPWM();
            }
            else if (!strcmp(type,"Temperature"))
            { 
                createTemperature();
            }
            else if (!strcmp(type,"Analog In"))
            {
                createAnalogIn();
            }
            else if (!strcmp(type,"MCU Temperature"))
            {
                createMcuTemperature();
            }
            else if (!strcmp(type,"RGB"))
            {
                createRgb();
            }
            else if (!strcmp(type,"Switch"))
            {
                createSwitch();
            }
            else if (!strcmp(type,"QEI"))
            {
                createQEI();
            }
        }
        else if (!strcmp(thread,"On load"))
        {
            printf("\nOn load - run once module\n");


            if (!strcmp(type,"MCP4451")) // digipot
            {
				createMCP4451();
            }
            else if (!strcmp(type,"Motor Power"))
            {
                createMotorPower();
            }
            else if (!strcmp(type,"TMC2208"))
            {
                createTMC2208();
            }
            else if (!strcmp(type,"TMC2209"))
            {
                createTMC2209();
            }
        }
    }
}


void debugThreadHigh()
{
    //Module* debugOnB = new Debug("PC_1", 1);
    //baseThread->registerModule(debugOnB);

    //Module* debugOnS = new Debug("PC_3", 1);
    //servoThread->registerModule(debugOnS);

    //Module* debugOnC = new Debug("PE_6", 1);
    //commsThread->registerModule(debugOnC);
}

void debugThreadLow()
{
    //Module* debugOffB = new Debug("PC_1", 0);
    //baseThread->registerModule(debugOffB); 

    //Module* debugOffS = new Debug("PC_3", 0);
    //servoThread->registerModule(debugOffS);

    //commsThread->startThread();
    //Module* debugOffC = new Debug("PE_6", 0);
    //commsThread->registerModule(debugOffC); 
}

#if REMORA_DEBUG
// Debug output on the console UART (Manta M8P: EXP2 pin 7, 115200 baud)

#include "bootInfo.h"
#ifdef BOARD_RAW_CONSOLE
#include "rawConsole.h"     // register level console, replaces the mbed serial console in debug builds
#endif

void debugBootInfo()
{
    printf("[debug] %s, %s, SystemCoreClock %lu Hz\n", BOARD_NAME, FAMILY_NAME, (unsigned long)SystemCoreClock);
#ifdef REMORA_HAS_BOOT_INFO
    familyDebugBootInfo();                  // reset cause, and what the family kept over the reset
#endif
}

void debugLinkReport(int state)
{
    // printf blocks the main loop (~87 us per character), so only report while the link is not
    // running, a report while running would make the board miss SPI frames and drop the link
    static const char* const names[] = {"SETUP", "START", "IDLE", "RUNNING", "STOP", "RESET", "WDRESET"};
    static uint32_t last = 0;

    if (state == ST_RUNNING || (remoraMillis() - last) < 1000) return;
    last = remoraMillis();

    printf("[debug] %s reset-pin=%d frames=%lu read=%lu write=%lu rejected=%lu (last 0x%08lx) torn=%lu rearms=%lu lost=%lu late=%lu dma-timeouts=%lu config=%s\n",
           names[state], (int)PRUreset,
           (unsigned long)comms->dbgFrames, (unsigned long)comms->dbgReads, (unsigned long)comms->dbgWrites,
           (unsigned long)comms->dbgRejects, (unsigned long)comms->dbgLastBad, (unsigned long)comms->dbgTorn, (unsigned long)comms->dbgRearms, (unsigned long)comms->dbgLost, (unsigned long)comms->dbgLate, (unsigned long)comms->dbgTimeouts,
           configError ? "ERROR" : "ok");

#ifdef REMORA_HAS_THREAD_STATS
    if (baseThread && servoThread)
    {
        // average in 0.1 us since the last report: a base run is a few us, a 40 kHz period 25 us
#ifdef THREAD_TICKS_PER_US
        uint32_t tpu = THREAD_TICKS_PER_US();
#else
        uint32_t tpu = SystemCoreClock / 1000000;
#endif
        uint32_t bAvg = baseThread->takeAverage() * 10 / tpu, sAvg = servoThread->takeAverage() * 10 / tpu;
        printf("[debug] load: base avg %lu.%lu max %lu/%lu us, %lu overruns; servo avg %lu.%lu max %lu/%lu us, %lu overruns\n",
               (unsigned long)(bAvg / 10), (unsigned long)(bAvg % 10),
               (unsigned long)(baseThread->maxTicks / tpu), (unsigned long)(baseThread->periodTicks() / tpu),
               (unsigned long)baseThread->overruns,
               (unsigned long)(sAvg / 10), (unsigned long)(sAvg % 10),
               (unsigned long)(servoThread->maxTicks / tpu), (unsigned long)(servoThread->periodTicks() / tpu),
               (unsigned long)servoThread->overruns);
    }
#endif
    stepgenInterruptReport();
}
#endif

int main()
{
    
    enum State currentState;
    enum State prevState;

    crumb("main");

#if REMORA_DEBUG && defined(BOARD_RAW_CONSOLE)
    rawConsolePuts("[raw] main\n");
#endif

#ifdef RCC_FLAG_SFTRST
    // before debugBootInfo(), which clears the reset flags in debug builds
    softwareReset = __HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST);
#endif

    comms->setStatus(false);
    comms->setError(false);
    currentState = ST_SETUP;
    prevState = ST_RESET;

    crumb("main: first printf next");
    printf("\nRemora PRU - Programmable Realtime Unit \n");
    printf("\n Mbed-OS6 \n");
    printf("\n Remora-spi Driver \n");

#if REMORA_DEBUG
    debugBootInfo();
#endif

    // the watchdog starts in the SETUP state, right after the SD card is read

    while(1)
    {
      // the main loop does very little, keeping the Watchdog serviced and
      // resetting the rxData buffer if there is a loss of SPI commmunication
      // with LinuxCNC. Everything else is done via DMA and within the
      // two threads- Base and Servo threads that run the Modules.

    watchdog.kick();

#ifdef SD_UPLOAD
    // SD card upload from the Raspberry Pi while LinuxCNC is offline, suspends normal operation
    sdUpload.service();
    if (sdUpload.isActive())
    {
        comms->SPItasks();
        continue;
    }
#endif

#ifdef CAN_HUB
    // CAN expansion nodes; silent while the SPI link runs (blocking printf would cost frames)
    if (canHub)
    {
        // rxData.outputs is not 16-bit aligned (offset 61), read it bytewise
        const volatile uint8_t* out = &rxData.rxBuffer[offsetof(rxData_t, outputs)];
        uint16_t outputs = (uint16_t)(out[0] | (out[1] << 8));

        canHub->service(remoraMillis(), currentState == ST_RUNNING, commsLost, outputs);
        canMergeInputs();
    }
#endif

#if REMORA_DEBUG
    debugLinkReport(currentState);
#ifdef BOARD_RAW_CONSOLE
    rawHeartbeat();
#endif
#endif

    switch(currentState){
        case ST_SETUP:
            // do setup tasks
            if (currentState != prevState)
            {
                printf("\n## Entering SETUP state\n");
            }
            prevState = currentState;

            readJsonConfig();

            // right after the SD card, before any output pin is set up: a slow card (mount retries
            // on a badly formatted one) must not reset the board in a loop, which would hide the
            // error from remora-upload. Everything that can drive a heater, fan or motor runs
            // under the watchdog from here on.
            watchdog.start(2000);

            setup();
            deserialiseJSON();
#ifdef SD_UPLOAD
            sdUpload.setConfigInfo(configFound, configError, sdCardError, configSize, configCrc);
#endif
#ifdef CAN_HUB
            configCan();
#endif
            configThreads();
            createThreads();
            //debugThreadHigh();
            loadModules();
            //debugThreadLow();

            currentState = ST_START;
            break; 

        case ST_START:
            // do start tasks
            if (currentState != prevState)
            {
                printf("\n## Entering START state\n");
            }
            prevState = currentState;

            if (!threadsRunning)
            {
                // Start the threads
                printf("\nStarting the BASE thread\n");
                baseThread->startThread();
                
                printf("\nStarting the SERVO thread\n");
                servoThread->startThread();

                threadsRunning = true;

                // wait for threads to read IO before testing for PRUreset
                //wait(1);
                //ThisThread::sleep_for(100);
                wait_us(1000000);
            }

            if (PRUreset)
            {
                // RPi outputs default is high until configured when LinuxCNC spiPRU component is started, PRUreset pin will be high
                // stay in start state until LinuxCNC is started
                currentState = ST_START;
            }
            else
            {
                currentState = ST_IDLE;
            }
            
            break;


        case ST_IDLE:
            // do something when idle
            if (currentState != prevState)
            {
                printf("\n## Entering IDLE state\n");
            }
            prevState = currentState;

            // check to see if there there has been SPI errors
            if (comms->getError())
            {
                printf("Communication data error\n");
                comms->setError(false);
            }

            //wait for SPI data before changing to running state
            if (comms->getStatus())
            {
                currentState = ST_RUNNING;
            }

            if (PRUreset) 
            {
                currentState = ST_WDRESET;
            }

            break;

        case ST_RUNNING:
            // do running tasks
            if (currentState != prevState)
            {
                printf("\n## Entering RUNNING state\n");
            }
            prevState = currentState;

            if (comms->getStatus() == false)
            {
                currentState = ST_RESET;
            }

            if (PRUreset) 
            {
                currentState = ST_WDRESET;
            }

            break;

        case ST_STOP:
            // do stop tasks
            if (currentState != prevState)
            {
                printf("\n## Entering STOP state\n");
            }
            prevState = currentState;


            currentState = ST_STOP;
            break;

        case ST_RESET:
            // do reset tasks
            if (currentState != prevState)
            {
                printf("\n## Entering RESET state\n");
            }
            prevState = currentState;

            // set all of the rxData buffer to 0
            // rxData.rxBuffer is volatile so need to do this the long way. memset cannot be used for volatile
            printf("   Resetting rxBuffer\n");
            {
                int n = sizeof(rxData.rxBuffer);
                while(n-- > 0)
                {
                    rxData.rxBuffer[n] = 0;
                }
            }

            currentState = ST_IDLE;
            break;

        case ST_WDRESET:
            // do a watch dog reset
            printf("\n## Entering WDRESET state\n");

            // force a watchdog reset by looping here
            while(1){}

            break;
      }

    comms->SPItasks();

    reportMcuTemp();
    rgbService();
    tmcService();                           // the TMC2209 UART: checks and re-configures

#ifdef CAN_HUB
    // remote joints: the new frequency commands go to the nodes right after each WRITE frame
    if (canHub && canHub->jointMask())
    {
        static uint32_t writes = 0;
        bool fresh = comms->dbgWrites != writes;
        writes = comms->dbgWrites;
        canHub->serviceJoints(remoraMillis(), fresh, commsLost, rxData.jointFreqCmd, rxData.jointEnable,
                              txData.jointFeedback);
    }
    // node temperatures into the process variables, set points to the node PWM outputs
    if (canHub)
    {
        canHub->writeVariables(txData.processVariable);
        canHub->servicePwm(remoraMillis(), rxData.setPoint);
        canHub->serviceRgb(remoraMillis(), rxData.setPoint);
    }
#endif

    //ThisThread::sleep_for(LOOP_TIME);
    //wait(LOOP_TIME);
    //wait_us(LOOP_TIME * 1000000);

    }
}

#endif // !REMORA_CAN_NODE && !REMORA_AMS_NODE
