/********************************************************************
* Description:  remora-uart.c
*               HAL component for an 8-bit Remora board (Creality v1.1.x,
*               ATmega1284P) on a serial port at 500 kbaud: the hardware
*               UART of the CB1 / Raspberry Pi header, or the board's USB
*               port (CH340). Frames: remoraUart.h.
*
*               The HAL pins are those of remora-spi (remora.joint.N.*,
*               remora.SP.N, remora.PV.N, remora.input.NN, remora.output.NN,
*               remora.SPI-enable / -reset / -status), so a HAL file of a
*               remora-spi machine only needs the loadrt line changed.
*
*               Joints 0 ... 3: X, Y, Z, E. SP.0 hotend heater, SP.1 bed
*               heater, SP.2 part fan, in % (0 ... 100). PV.0 hotend, PV.1
*               bed temperature in C from the thermistor ADC (Beta formula,
*               remora.PV.N.beta / .r0 / .t0 / .pullup), 999 on a sensor
*               error, as the local Remora Temperature module.
*
*               Every servo period: remora.read takes the newest reply that
*               came in, remora.update-freq computes the step frequencies,
*               remora.write sends the command. A reply arrives one or two
*               periods after its command: without one this period the
*               position feedback is dead reckoned from the frequencies
*               sent, bad_reply_max periods in a row and SPI-status drops.
*
* Based on remora-spi.c by Scott Alford (GPL)
* License: GPL Version 3
********************************************************************/

#include "rtapi.h"
#include "rtapi_app.h"
#include "hal.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <linux/serial.h>

#include "remoraUart.h"

#define MODNAME "remora-uart"
#define PREFIX "remora"

MODULE_AUTHOR("Remora");
MODULE_DESCRIPTION("Driver for 8-bit Remora boards on a serial port");
MODULE_LICENSE("GPL v3");

#define JOINTS              RU_JOINTS
#define SET_POINTS          RU_PWMS
#define PROCESS_VARIABLES   RU_ADCS
#define DIGITAL_OUTPUTS     16
#define DIGITAL_INPUTS      16
#define BASE_FREQ_DEFAULT   20000           // the firmware's STEPGEN_BASE_FREQ
#define TEMP_ERROR          999.0

typedef struct {
    hal_bit_t   *enable;
    hal_bit_t   *reset;
    bool        resetOld;
    hal_bit_t   *status;
    hal_bit_t   *heaterCut;                 // the board's own heater limit cut a heater
    hal_u32_t   *badCount;                  // frames with a wrong CRC
    hal_u32_t   *missed;                    // periods without a reply
    hal_u32_t   *missedRunMax;
    hal_u32_t   *writeErrors;
    hal_bit_t   *stepperEnable[JOINTS];
    int         pos_mode[JOINTS];
    hal_float_t *pos_cmd[JOINTS];
    hal_float_t *vel_cmd[JOINTS];
    hal_float_t *pos_fb[JOINTS];
    hal_s32_t   *count[JOINTS];
    hal_float_t pos_scale[JOINTS];
    float       freq[JOINTS];
    hal_float_t *freq_cmd[JOINTS];
    hal_float_t maxvel[JOINTS];
    hal_float_t maxaccel[JOINTS];
    hal_float_t *pgain[JOINTS];
    hal_float_t *ff1gain[JOINTS];
    hal_float_t *deadband[JOINTS];
    float       old_scale[JOINTS];
    float       prev_cmd[JOINTS];
    float       cmd_d[JOINTS];
    hal_float_t *setPoint[SET_POINTS];
    hal_float_t *processVariable[PROCESS_VARIABLES];
    hal_u32_t   *adc[PROCESS_VARIABLES];
    hal_float_t beta[PROCESS_VARIABLES];
    hal_float_t r0[PROCESS_VARIABLES];
    hal_float_t t0[PROCESS_VARIABLES];
    hal_float_t pullup[PROCESS_VARIABLES];
    hal_bit_t   *outputs[DIGITAL_OUTPUTS];
    hal_bit_t   *inputs[DIGITAL_INPUTS * 2];
} data_t;

static data_t *data;

static int          comp_id;
static const char   *modname = MODNAME;
static const char   *prefix = PREFIX;
static int          fd = -1;

static long         old_dtns;
static double       dt;
static double       recip_dt;

static int32_t      count[JOINTS];          // position LinuxCNC sees
static int32_t      position[JOINTS];       // from the board's counts, extended to 32 bit
static uint32_t     rawCount[JOINTS];       // the last 24-bit counts
static bool         haveRaw;                // rawCount holds a reply of this connection
static uint8_t      seq;
static ruParser_t   parser;
static bool         armed;                  // a reset edge: connect, until a reply comes or the attempt times out
static int          armedPeriods;
static int          missedRun;

typedef enum CONTROL { POSITION, VELOCITY, INVALID } CONTROL;

char *ctrl_type[JOINTS] = { "p" };
RTAPI_MP_ARRAY_STRING(ctrl_type, JOINTS, "control type (pos or vel)");

int PRU_base_freq = -1;
RTAPI_MP_INT(PRU_base_freq, "base thread frequency of the firmware, default 20000");

char *serial_dev = "";
RTAPI_MP_STRING(serial_dev, "serial port, e.g. /dev/ttyS1 (CB1 header UART), /dev/ttyAMA0 (Pi), /dev/ttyUSB0 (USB)");

int bad_reply_max = 10;
RTAPI_MP_INT(bad_reply_max, "periods without a reply tolerated before SPI-status drops (default 10, min 2)");

#define CONNECT_PERIODS 100                 // a reset edge waits this long for the first reply

static void update_freq(void *arg, long period);
static void uart_read(void *arg, long period);
static void uart_write(void *arg, long period);
static CONTROL parse_ctrl_type(const char *ctrl);


static int open_port(void)
{
    struct termios tio;
    struct serial_struct ss;

    fd = open(serial_dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: cannot open %s: %s\n", modname, serial_dev, strerror(errno));
        return 0;
    }
    if (tcgetattr(fd, &tio) != 0)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: %s is no serial port: %s\n", modname, serial_dev, strerror(errno));
        return 0;
    }
    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CRTSCTS | CSTOPB | PARENB);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (cfsetispeed(&tio, B500000) != 0 || cfsetospeed(&tio, B500000) != 0 || tcsetattr(fd, TCSANOW, &tio) != 0)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: %s does not take 500000 baud: %s\n", modname, serial_dev, strerror(errno));
        return 0;
    }
    // best effort: the driver passes received bytes on without delay
    if (ioctl(fd, TIOCGSERIAL, &ss) == 0)
    {
        ss.flags |= ASYNC_LOW_LATENCY;
        ioctl(fd, TIOCSSERIAL, &ss);
    }
    tcflush(fd, TCIOFLUSH);
    rtapi_print_msg(RTAPI_MSG_INFO, "%s: %s at 500000 baud\n", modname, serial_dev);
    return 1;
}


int rtapi_app_main(void)
{
    char name[HAL_NAME_LEN + 1];
    int n, retval;

    for (n = 0; n < JOINTS; n++)
    {
        if (parse_ctrl_type(ctrl_type[n]) == INVALID)
        {
            rtapi_print_msg(RTAPI_MSG_ERR, "%s: bad control type '%s' for joint %i (must be 'p' or 'v')\n",
                            modname, ctrl_type[n], n);
            return -1;
        }
    }
    if (PRU_base_freq == -1) PRU_base_freq = BASE_FREQ_DEFAULT;
    if (PRU_base_freq < 1000 || PRU_base_freq > 100000)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: PRU_base_freq %d out of range\n", modname, PRU_base_freq);
        return -1;
    }
    if (bad_reply_max < 2) bad_reply_max = 2;
    if (!serial_dev || !*serial_dev)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: serial_dev= is missing, e.g. serial_dev=/dev/ttyS1\n", modname);
        return -1;
    }

    comp_id = hal_init(modname);
    if (comp_id < 0)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: hal_init() failed\n", modname);
        return -1;
    }
    data = hal_malloc(sizeof(data_t));
    if (!data)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: hal_malloc() failed\n", modname);
        hal_exit(comp_id);
        return -1;
    }
    memset(data, 0, sizeof(*data));
    if (!open_port())
    {
        if (fd >= 0) close(fd);
        hal_exit(comp_id);
        return -1;
    }
    ruParserInit(&parser, RU_TYPE_REPLY, RU_REPLY_LEN);

    // link pins with the remora-spi names
    retval = hal_pin_bit_newf(HAL_IN, &(data->enable), comp_id, "%s.SPI-enable", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_bit_newf(HAL_IN, &(data->reset), comp_id, "%s.SPI-reset", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_bit_newf(HAL_OUT, &(data->status), comp_id, "%s.SPI-status", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_bit_newf(HAL_OUT, &(data->heaterCut), comp_id, "%s.heater-cut", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_u32_newf(HAL_OUT, &(data->badCount), comp_id, "%s.SPI-bad-count", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_u32_newf(HAL_OUT, &(data->missed), comp_id, "%s.link-missed", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_u32_newf(HAL_OUT, &(data->missedRunMax), comp_id, "%s.link-missed-run-max", prefix);
    if (retval != 0) goto error;
    retval = hal_pin_u32_newf(HAL_OUT, &(data->writeErrors), comp_id, "%s.SPI-transfer-errors", prefix);
    if (retval != 0) goto error;

    for (n = 0; n < JOINTS; n++)
    {
        data->pos_mode[n] = (parse_ctrl_type(ctrl_type[n]) == POSITION);

        retval = hal_pin_bit_newf(HAL_IN, &(data->stepperEnable[n]), comp_id, "%s.joint.%01d.enable", prefix, n);
        if (retval != 0) goto error;
        retval = hal_pin_float_newf(HAL_IN, &(data->pos_cmd[n]), comp_id, "%s.joint.%01d.pos-cmd", prefix, n);
        if (retval < 0) goto error;
        if (!data->pos_mode[n])
        {
            retval = hal_pin_float_newf(HAL_IN, &(data->vel_cmd[n]), comp_id, "%s.joint.%01d.vel-cmd", prefix, n);
            if (retval < 0) goto error;
        }
        retval = hal_pin_float_newf(HAL_OUT, &(data->freq_cmd[n]), comp_id, "%s.joint.%01d.freq-cmd", prefix, n);
        if (retval < 0) goto error;
        retval = hal_pin_float_newf(HAL_OUT, &(data->pos_fb[n]), comp_id, "%s.joint.%01d.pos-fb", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->pos_scale[n]), comp_id, "%s.joint.%01d.scale", prefix, n);
        if (retval < 0) goto error;
        data->pos_scale[n] = 1.0;
        retval = hal_pin_s32_newf(HAL_OUT, &(data->count[n]), comp_id, "%s.joint.%01d.counts", prefix, n);
        if (retval < 0) goto error;
        retval = hal_pin_float_newf(HAL_IN, &(data->pgain[n]), comp_id, "%s.joint.%01d.pgain", prefix, n);
        if (retval < 0) goto error;
        retval = hal_pin_float_newf(HAL_IN, &(data->ff1gain[n]), comp_id, "%s.joint.%01d.ff1gain", prefix, n);
        if (retval < 0) goto error;
        retval = hal_pin_float_newf(HAL_IN, &(data->deadband[n]), comp_id, "%s.joint.%01d.deadband", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->maxvel[n]), comp_id, "%s.joint.%01d.maxvel", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->maxaccel[n]), comp_id, "%s.joint.%01d.maxaccel", prefix, n);
        if (retval < 0) goto error;
        data->maxaccel[n] = 1.0;
    }

    for (n = 0; n < SET_POINTS; n++)
    {
        retval = hal_pin_float_newf(HAL_IN, &(data->setPoint[n]), comp_id, "%s.SP.%01d", prefix, n);
        if (retval < 0) goto error;
    }
    for (n = 0; n < PROCESS_VARIABLES; n++)
    {
        retval = hal_pin_float_newf(HAL_OUT, &(data->processVariable[n]), comp_id, "%s.PV.%01d", prefix, n);
        if (retval < 0) goto error;
        *(data->processVariable[n]) = TEMP_ERROR;
        retval = hal_pin_u32_newf(HAL_OUT, &(data->adc[n]), comp_id, "%s.PV.%01d.adc", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->beta[n]), comp_id, "%s.PV.%01d.beta", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->r0[n]), comp_id, "%s.PV.%01d.r0", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->t0[n]), comp_id, "%s.PV.%01d.t0", prefix, n);
        if (retval < 0) goto error;
        retval = hal_param_float_newf(HAL_RW, &(data->pullup[n]), comp_id, "%s.PV.%01d.pullup", prefix, n);
        if (retval < 0) goto error;
        // Ender 3 stock: 100k NTC, beta 3950, 4.7k pull up
        data->beta[n] = 3950.0;
        data->r0[n] = 100000.0;
        data->t0[n] = 25.0;
        data->pullup[n] = 4700.0;
    }
    for (n = 0; n < DIGITAL_OUTPUTS; n++)
    {
        retval = hal_pin_bit_newf(HAL_IN, &(data->outputs[n]), comp_id, "%s.output.%02d", prefix, n);
        if (retval != 0) goto error;
    }
    for (n = 0; n < DIGITAL_INPUTS; n++)
    {
        retval = hal_pin_bit_newf(HAL_OUT, &(data->inputs[n]), comp_id, "%s.input.%02d", prefix, n);
        if (retval != 0) goto error;
        retval = hal_pin_bit_newf(HAL_OUT, &(data->inputs[n + DIGITAL_INPUTS]), comp_id, "%s.input.%02d.not", prefix, n);
        if (retval != 0) goto error;
        *(data->inputs[n + DIGITAL_INPUTS]) = 1;
    }

error:
    if (retval < 0)
    {
        rtapi_print_msg(RTAPI_MSG_ERR, "%s: pin export failed with err=%i\n", modname, retval);
        close(fd);
        hal_exit(comp_id);
        return -1;
    }

    rtapi_snprintf(name, sizeof(name), "%s.update-freq", prefix);
    retval = hal_export_funct(name, update_freq, data, 1, 0, comp_id);
    if (retval < 0) goto export_error;
    rtapi_snprintf(name, sizeof(name), "%s.write", prefix);
    retval = hal_export_funct(name, uart_write, data, 0, 0, comp_id);
    if (retval < 0) goto export_error;
    rtapi_snprintf(name, sizeof(name), "%s.read", prefix);
    retval = hal_export_funct(name, uart_read, data, 1, 0, comp_id);
    if (retval < 0) goto export_error;

    rtapi_print_msg(RTAPI_MSG_INFO, "%s: installed driver\n", modname);
    hal_ready(comp_id);
    return 0;

export_error:
    rtapi_print_msg(RTAPI_MSG_ERR, "%s: function export failed\n", modname);
    close(fd);
    hal_exit(comp_id);
    return -1;
}


void rtapi_app_exit(void)
{
    if (fd >= 0) close(fd);
    hal_exit(comp_id);
}


// the Remora Temperature module's formula: ADC 0 ... 65535 over the pull up, Beta
static double thermistor(uint16_t adc, int n)
{
    if (adc < 64 || adc > 65535 - 64) return TEMP_ERROR;          // shorted / open
    double r = data->pullup[n] / ((65536.0 / adc) - 1.0);
    if (data->beta[n] <= 0 || data->r0[n] <= 0 || r <= 0) return TEMP_ERROR;
    double t = 1.0 / ((1.0 / (data->t0[n] + 273.15)) + (log(r / data->r0[n]) / data->beta[n])) - 273.15;
    return t > 0.0 ? t : TEMP_ERROR;
}


static void dead_reckon(void)
{
    int i;
    for (i = 0; i < JOINTS; i++)
    {
        double d = data->freq[i] * dt;
        count[i] += (int32_t)(d >= 0 ? d + 0.5 : d - 0.5);
        *(data->count[i]) = count[i];
        *(data->pos_fb[i]) = (float)count[i] / data->pos_scale[i];
    }
}


static void link_lost(const char *why)
{
    *(data->status) = 0;
    armed = false;
    missedRun = 0;
    rtapi_print_msg(RTAPI_MSG_ERR, "%s: link lost: %s\n", modname, why);
}


static void take_reply(const ruReply_t *r)
{
    int i;

    if (r->version != RU_VERSION)
    {
        if (*(data->status) || armed) link_lost("the firmware speaks another link version, update both");
        return;
    }
    // the board restarted while LinuxCNC ran: the motors were off for a moment, E-stop
    if ((r->status & RU_ST_RESET) && *(data->status))
    {
        link_lost((r->status & RU_ST_WATCHDOG) ? "the board was reset by its watchdog" : "the board was reset");
        haveRaw = false;
        return;
    }

    // positions: 24-bit counts extended; the first reply of a connection continues where LinuxCNC is
    for (i = 0; i < JOINTS; i++)
    {
        if (haveRaw) position[i] += ruDelta24(r->count[i], rawCount[i]);
        rawCount[i] = r->count[i];
        count[i] = position[i];
        *(data->count[i]) = count[i];
        *(data->pos_fb[i]) = (float)count[i] / data->pos_scale[i];
    }
    haveRaw = true;

    for (i = 0; i < DIGITAL_INPUTS; i++)
    {
        bool on = (r->inputs >> i) & 1;
        *(data->inputs[i]) = on;
        *(data->inputs[i + DIGITAL_INPUTS]) = !on;
    }
    for (i = 0; i < PROCESS_VARIABLES; i++)
    {
        *(data->adc[i]) = r->adc[i];
        *(data->processVariable[i]) = thermistor(r->adc[i], i);
    }
    *(data->heaterCut) = (r->status & RU_ST_HEATER_CUT) != 0;
}


static void uart_read(void *arg, long period)
{
    uint8_t buf[256];
    ruReply_t reply;
    bool got = false;
    ssize_t n;
    int i;
    (void)arg;
    (void)period;

    if (*(data->reset) && !data->resetOld)
    {
        armed = true;                       // connect (again)
        armedPeriods = 0;
        haveRaw = false;
    }
    data->resetOld = *(data->reset);

    // everything that came in, the newest complete reply counts
    while ((n = read(fd, buf, sizeof(buf))) > 0)
    {
        for (i = 0; i < n; i++)
        {
            if (!ruParserFeed(&parser, buf[i])) continue;
            ruUnpackReply(parser.frame, &reply);
            got = true;
        }
    }
    *(data->badCount) = parser.bad;

    if (!*(data->enable))
    {
        *(data->status) = 0;
        armed = false;
        return;
    }
    if (!*(data->status) && !armed) return;

    if (got)
    {
        take_reply(&reply);
        if (armed && (reply.version == RU_VERSION) && !(*(data->status)))
        {
            *(data->status) = 1;
            armed = false;
            rtapi_print_msg(RTAPI_MSG_INFO, "%s: board connected\n", modname);
        }
        missedRun = 0;
        return;
    }

    if (armed)
    {
        if (++armedPeriods > CONNECT_PERIODS)
        {
            armed = false;
            rtapi_print_msg(RTAPI_MSG_ERR, "%s: no answer from the board on %s (wiring, firmware, baud?)\n",
                            modname, serial_dev);
        }
        return;
    }

    // a period without a reply: the next one carries the true counts
    *(data->missed) += 1;
    if ((uint32_t)++missedRun > *(data->missedRunMax)) *(data->missedRunMax) = missedRun;
    if (missedRun >= bad_reply_max) link_lost("no replies");
    else dead_reckon();
}


static void uart_write(void *arg, long period)
{
    ruCommand_t c;
    uint8_t f[RU_CMD_LEN];
    int i;
    (void)arg;
    (void)period;

    // only while connected or connecting: without commands the board stops after 100 ms
    if (!*(data->enable) || (!*(data->status) && !armed)) return;

    memset(&c, 0, sizeof(c));
    c.seq = seq++;
    for (i = 0; i < JOINTS; i++)
    {
        c.freq[i] = (int32_t)lrintf(data->freq[i]);
        if (*(data->stepperEnable[i])) c.enable |= (uint8_t)(1u << i);
    }
    for (i = 0; i < DIGITAL_OUTPUTS; i++) if (*(data->outputs[i])) c.outputs |= (uint16_t)(1u << i);
    for (i = 0; i < SET_POINTS; i++)
    {
        double sp = *(data->setPoint[i]);
        if (!(sp > 0.0)) sp = 0.0;          // also NaN
        if (sp > 100.0) sp = 100.0;
        c.duty[i] = (uint16_t)lrint(sp * (RU_DUTY_FULL / 100.0));
    }
    ruPackCommand(&c, f);
    if (write(fd, f, RU_CMD_LEN) != RU_CMD_LEN) *(data->writeErrors) += 1;
}


static void update_freq(void *arg, long period)
{
    int i;
    data_t *d = (data_t *)arg;
    double max_ac, vel_cmd, dv, new_vel, max_freq, desired_freq;
    double error, command, feedback, periodrecip;
    float pgain, ff1gain, deadband;

    periodrecip = 1.0 / (period * 0.000000001);
    if (period != old_dtns)
    {
        old_dtns = period;
        dt = period * 0.000000001;
        recip_dt = 1.0 / dt;
    }

    for (i = 0; i < JOINTS; i++)
    {
        if (d->pos_scale[i] != d->old_scale[i])
        {
            d->old_scale[i] = d->pos_scale[i];
            if ((d->pos_scale[i] < 1e-20) && (d->pos_scale[i] > -1e-20)) d->pos_scale[i] = 1.0;
        }

        // a step pulse lasts one base period: half the base frequency at most
        max_freq = PRU_base_freq / 2.0;
        if (d->maxvel[i] <= 0.0) d->maxvel[i] = 0.0;
        else
        {
            desired_freq = d->maxvel[i] * fabs(d->pos_scale[i]);
            if (desired_freq > max_freq) d->maxvel[i] = max_freq / fabs(d->pos_scale[i]);
            else max_freq = d->maxvel[i] * fabs(d->pos_scale[i]);
        }

        max_ac = max_freq * recip_dt;
        if (d->maxaccel[i] <= 0.0) d->maxaccel[i] = 0.0;
        else
        {
            if ((d->maxaccel[i] * fabs(d->pos_scale[i])) > max_ac) d->maxaccel[i] = max_ac / fabs(d->pos_scale[i]);
            else max_ac = d->maxaccel[i] * fabs(d->pos_scale[i]);
        }

        if (d->pos_mode[i])
        {
            pgain = *(d->pgain[i]) != 0 ? *(d->pgain[i]) : 1.0;
            ff1gain = *(d->ff1gain[i]) != 0 ? *(d->ff1gain[i]) : 1.0;
            deadband = *(d->deadband[i]) != 0 ? *(d->deadband[i]) : 1 / d->pos_scale[i];

            command = *(d->pos_cmd[i]);
            feedback = *(d->pos_fb[i]);
            error = command - feedback;
            if (error > deadband) error -= deadband;
            else if (error < -deadband) error += deadband;
            else error = 0;

            d->cmd_d[i] = (command - d->prev_cmd[i]) * periodrecip;
            d->prev_cmd[i] = command;
            vel_cmd = pgain * error + d->cmd_d[i] * ff1gain;
        }
        else vel_cmd = *(d->vel_cmd[i]);

        vel_cmd = vel_cmd * d->pos_scale[i];
        if (vel_cmd > max_freq) vel_cmd = max_freq;
        else if (vel_cmd < -max_freq) vel_cmd = -max_freq;

        dv = max_ac * dt;
        if (vel_cmd > (d->freq[i] + dv)) new_vel = d->freq[i] + dv;
        else if (vel_cmd < (d->freq[i] - dv)) new_vel = d->freq[i] - dv;
        else new_vel = vel_cmd;

        if (*(d->stepperEnable[i]) == 0) new_vel = 0;   // this joint (remora-spi tests joint 0 only)

        d->freq[i] = new_vel;
        *(d->freq_cmd[i]) = d->freq[i];
    }
}


static CONTROL parse_ctrl_type(const char *ctrl)
{
    if (!ctrl || !*ctrl || *ctrl == 'p' || *ctrl == 'P') return POSITION;
    if (*ctrl == 'v' || *ctrl == 'V') return VELOCITY;
    return INVALID;
}
