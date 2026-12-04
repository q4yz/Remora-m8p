/*
 * PC unit test for LinuxCNC/Components/Remora-spi/remora-spi.c
 *
 * Covers:
 *  - Packed txData_t / rxData_t 64-byte layout & CRC-8/SMBUS offsets
 *  - CRC-8/SMBUS test vectors and single-bit flip detection across all 64 bytes
 *  - spi_write() and spi_read() TX CRC-8 stamping (single_frame=0 and 1)
 *  - spi_read() RX CRC-8 validation, SPI-crc-errors, badCount/badRunMax,
 *    dead_reckon(), bad_reply_max status drop, PRU_OVERTEMP, PRU_ESTOP,
 *    PRU_UPLOAD exemption, host xferErrors, and spike filter
 *  - update_freq() position/velocity modes, default pgain=20.0 & overrides,
 *    ff1gain, deadband, maxvel, maxaccel, stepperEnable
 *  - Closed-loop plant simulation (1 ms and 2 ms SPI delay, step & trapezoidal
 *    ramp) comparing default pgain=20.0 vs legacy pgain=1.0
 */

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t  hal_bit_t;
typedef double   hal_float_t;
typedef int32_t  hal_s32_t;
typedef uint32_t hal_u32_t;

#define RTAPI_MSG_ERR  1
#define RTAPI_MSG_INFO 3
#define RTAPI_MP_INT(var, desc)
#define RTAPI_MP_STRING(var, desc)
#define RTAPI_MP_ARRAY_STRING(var, num, desc)
#define GSPI_DEFAULT_GPIOCHIP ""

static void rtapi_print(const char *fmt, ...) { (void)fmt; }
static void rtapi_print_msg(int level, const char *fmt, ...) { (void)level; (void)fmt; }

#include "remora-spi.c"

/* -------------------------------------------------------------------------
 * Test assertion helpers
 * ------------------------------------------------------------------------- */
static int failures = 0;

static void check(int ok, const char *what)
{
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) failures++;
}

/* -------------------------------------------------------------------------
 * Backing HAL storage & state reset
 * ------------------------------------------------------------------------- */
static data_t      test_data;
static hal_bit_t   b_SPIenable, b_SPIreset, b_PRUreset, b_SPIstatus, b_PRUovertemp;
static hal_u32_t   u_badHeader, u_badCount, u_xferErrors, u_badRunMax, u_crcErrors;
static hal_bit_t   b_stepperEnable[JOINTS];
static hal_float_t f_pos_cmd[JOINTS], f_vel_cmd[JOINTS], f_pos_fb[JOINTS], f_freq_cmd[JOINTS];
static hal_s32_t   s_count[JOINTS];
static hal_float_t f_pgain[JOINTS], f_ff1gain[JOINTS], f_deadband[JOINTS];
static hal_float_t f_setPoint[VARIABLES], f_processVariable[VARIABLES];
static hal_bit_t   b_outputs[DIGITAL_OUTPUTS];
static hal_bit_t   b_inputs[DIGITAL_INPUTS * 2];

/* Mock SPI transport state */
static int      mock_xfer_return = 1;
static int      mock_xfer_count  = 0;
static txData_t mock_last_tx;
static rxData_t mock_next_rx;
static int      mock_plant_mode  = 0;
static int      mock_tx_crc_bad  = 0;
static double   plant_steps[JOINTS];
static int32_t  plant_freq[JOINTS];

static void stamp_rx_crc(rxData_t *rx)
{
    rx->pad = 0;
    rx->crc = remora_crc8(rx->rxBuffer, SPIBUFSIZE - 1);
}

static int spi_transfer(void)
{
    mock_xfer_count++;
    memcpy(&mock_last_tx, &txData, sizeof(txData));

    if (!mock_xfer_return)
    {
        memset(&rxData, 0, sizeof(rxData));
        return 0;
    }

    if (mock_plant_mode)
    {
        /* Full-duplex plant: reply reflects current plant_steps; TX latches next plant_freq */
        memset(&rxData, 0, sizeof(rxData));
        rxData.header = PRU_DATA;
        for (int i = 0; i < JOINTS; i++)
        {
            double s = plant_steps[i];
            rxData.jointFeedback[i] = (int32_t)(s >= 0.0 ? floor(s + 0.5) : ceil(s - 0.5));
        }
        stamp_rx_crc(&rxData);

        if (txData.header == PRU_WRITE || txData.header == PRU_READ)
        {
            if (remora_crc8(txData.txBuffer, SPIBUFSIZE - 1) != txData.crc)
            {
                mock_tx_crc_bad++;
            }
            else if (txData.header == PRU_WRITE)
            {
                for (int i = 0; i < JOINTS; i++)
                {
                    plant_freq[i] = (txData.jointEnable & (1u << i)) ? txData.jointFreqCmd[i] : 0;
                }
            }
        }
        return 1;
    }

    memcpy(&rxData, &mock_next_rx, sizeof(rxData));
    return 1;
}

static void reset_state(void)
{
    memset(&test_data, 0, sizeof(test_data));
    memset(&txData, 0, sizeof(txData));
    memset(&rxData, 0, sizeof(rxData));
    memset(&mock_last_tx, 0, sizeof(mock_last_tx));
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    memset(plant_steps, 0, sizeof(plant_steps));
    memset(plant_freq, 0, sizeof(plant_freq));

    b_SPIenable = b_SPIreset = b_PRUreset = b_SPIstatus = b_PRUovertemp = 0;
    u_badHeader = u_badCount = u_xferErrors = u_badRunMax = u_crcErrors = 0;
    memset(b_stepperEnable, 0, sizeof(b_stepperEnable));
    memset(f_pos_cmd, 0, sizeof(f_pos_cmd));
    memset(f_vel_cmd, 0, sizeof(f_vel_cmd));
    memset(f_pos_fb, 0, sizeof(f_pos_fb));
    memset(f_freq_cmd, 0, sizeof(f_freq_cmd));
    memset(s_count, 0, sizeof(s_count));
    memset(f_pgain, 0, sizeof(f_pgain));
    memset(f_ff1gain, 0, sizeof(f_ff1gain));
    memset(f_deadband, 0, sizeof(f_deadband));
    memset(f_setPoint, 0, sizeof(f_setPoint));
    memset(f_processVariable, 0, sizeof(f_processVariable));
    memset(b_outputs, 0, sizeof(b_outputs));
    memset(b_inputs, 0, sizeof(b_inputs));

    data = &test_data;
    data->SPIenable   = &b_SPIenable;
    data->SPIreset    = &b_SPIreset;
    data->PRUreset    = &b_PRUreset;
    data->SPIstatus   = &b_SPIstatus;
    data->PRUovertemp = &b_PRUovertemp;
    data->badHeader   = &u_badHeader;
    data->badCount    = &u_badCount;
    data->xferErrors  = &u_xferErrors;
    data->badRunMax   = &u_badRunMax;
    data->crcErrors   = &u_crcErrors;

    for (int i = 0; i < JOINTS; i++)
    {
        data->stepperEnable[i] = &b_stepperEnable[i];
        data->pos_mode[i]      = 1;
        data->pos_cmd[i]       = &f_pos_cmd[i];
        data->vel_cmd[i]       = &f_vel_cmd[i];
        data->pos_fb[i]        = &f_pos_fb[i];
        data->count[i]         = &s_count[i];
        data->freq_cmd[i]      = &f_freq_cmd[i];
        data->pgain[i]         = &f_pgain[i];
        data->ff1gain[i]       = &f_ff1gain[i];
        data->deadband[i]      = &f_deadband[i];
        data->pos_scale[i]     = 1.0;
        data->old_scale[i]     = 0.0;
        data->maxvel[i]        = 0.0;
        data->maxaccel[i]      = 0.0;
        count[i]               = 0;
        old_count[i]           = 0;
        filter_count[i]        = 0;
        accum[i]               = 0;
    }
    for (int i = 0; i < VARIABLES; i++)
    {
        data->setPoint[i]        = &f_setPoint[i];
        data->processVariable[i] = &f_processVariable[i];
    }
    for (int i = 0; i < DIGITAL_OUTPUTS; i++)
    {
        data->outputs[i] = &b_outputs[i];
    }
    for (int i = 0; i < DIGITAL_INPUTS * 2; i++)
    {
        data->inputs[i] = &b_inputs[i];
    }

    PRU_base_freq    = PRU_BASEFREQ;
    single_frame     = 1;
    bad_reply_max    = 10;
    bad_reply_run    = 0;
    xfer_fail_run    = 0;
    old_dtns         = 0;
    dt               = 0.001;
    recip_dt         = 1000.0;
    mock_xfer_return = 1;
    mock_xfer_count  = 0;
    mock_plant_mode  = 0;
    mock_tx_crc_bad  = 0;
}

/* -------------------------------------------------------------------------
 * 1. Struct layout & CRC-8/SMBUS vector tests
 * ------------------------------------------------------------------------- */
static void test_layout_and_crc_vectors(void)
{
    check(sizeof(txData_t) == SPIBUFSIZE, "sizeof(txData_t) == 64");
    check(sizeof(rxData_t) == SPIBUFSIZE, "sizeof(rxData_t) == 64");
    check(offsetof(txData_t, crc) == SPIBUFSIZE - 1, "offsetof(txData_t, crc) == 63");
    check(offsetof(rxData_t, pad) == SPIBUFSIZE - 2, "offsetof(rxData_t, pad) == 62");
    check(offsetof(rxData_t, crc) == SPIBUFSIZE - 1, "offsetof(rxData_t, crc) == 63");

    const uint8_t vec[] = {'1','2','3','4','5','6','7','8','9'};
    check(remora_crc8(vec, 9) == 0xF4, "CRC-8/SMBUS('123456789') == 0xF4");

    uint8_t zeros[SPIBUFSIZE - 1];
    memset(zeros, 0x00, sizeof(zeros));
    check(remora_crc8(zeros, sizeof(zeros)) == 0x00, "CRC-8/SMBUS(63 x 0x00) == 0x00");

    const uint8_t one[1] = {0x01};
    check(remora_crc8(one, 1) == 0x07, "CRC-8/SMBUS({0x01}) == 0x07");

    /* Single-bit flips across all 64 bytes of a frame */
    uint8_t frame[SPIBUFSIZE];
    memset(frame, 0xFF, SPIBUFSIZE - 1);
    frame[SPIBUFSIZE - 1] = remora_crc8(frame, SPIBUFSIZE - 1);
    int all_detected = 1;
    for (int byte = 0; byte < SPIBUFSIZE; byte++)
    {
        for (int bit = 0; bit < 8; bit++)
        {
            frame[byte] ^= (uint8_t)(1u << bit);
            if (remora_crc8(frame, SPIBUFSIZE - 1) == frame[SPIBUFSIZE - 1])
            {
                all_detected = 0;
            }
            frame[byte] ^= (uint8_t)(1u << bit);
        }
    }
    check(all_detected, "single-bit flips at all 64 bytes detected by CRC-8");
}

/* -------------------------------------------------------------------------
 * 2. spi_write() and spi_read() TX CRC stamping
 * ------------------------------------------------------------------------- */
static void test_tx_crc_stamping(void)
{
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    b_stepperEnable[0] = 1;
    data->freq[0] = 12345.0f;
    f_setPoint[1] = 210.5;
    b_outputs[3] = 1;

    /* single_frame = 1: spi_write() stages txData with valid CRC-8, no transfer */
    single_frame = 1;
    spi_write();
    check(mock_xfer_count == 0, "spi_write single_frame=1 does not transfer");
    check(txData.header == PRU_WRITE, "spi_write sets PRU_WRITE header");
    check(txData.crc == remora_crc8(txData.txBuffer, SPIBUFSIZE - 1),
          "spi_write stamps valid CRC-8 (single_frame=1)");

    /* single_frame = 0: spi_write() stamps CRC-8 and transfers */
    single_frame = 0;
    data->freq[0] = -4321.0f;
    spi_write();
    check(mock_xfer_count == 1, "spi_write single_frame=0 calls spi_transfer");
    check(mock_last_tx.header == PRU_WRITE, "spi_write single_frame=0 transmits PRU_WRITE");
    check(mock_last_tx.crc == remora_crc8(mock_last_tx.txBuffer, SPIBUFSIZE - 1),
          "spi_write single_frame=0 transmits valid CRC-8");

    /* spi_read() in single_frame = 0 switches header to PRU_READ and re-stamps CRC-8 */
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_DATA;
    stamp_rx_crc(&mock_next_rx);
    spi_read();
    check(mock_last_tx.header == PRU_READ, "spi_read single_frame=0 transmits PRU_READ");
    check(mock_last_tx.crc == remora_crc8(mock_last_tx.txBuffer, SPIBUFSIZE - 1),
          "spi_read single_frame=0 re-stamps CRC-8 for PRU_READ");

    /* spi_read() in single_frame = 1 transmits PRU_WRITE with valid CRC-8 */
    single_frame = 1;
    spi_read();
    check(mock_last_tx.header == PRU_WRITE, "spi_read single_frame=1 transmits PRU_WRITE");
    check(mock_last_tx.crc == remora_crc8(mock_last_tx.txBuffer, SPIBUFSIZE - 1),
          "spi_read single_frame=1 stamps valid CRC-8 for PRU_WRITE");
}

/* -------------------------------------------------------------------------
 * 3. spi_read() RX CRC verification, dead_reckon, overtemp, estop, spike filter
 * ------------------------------------------------------------------------- */
static void test_spi_read_crc_and_faults(void)
{
    reset_state();
    b_SPIenable = 1;
    b_SPIreset  = 1;
    data->pos_scale[0] = 100.0;

    /* Valid PRU_DATA brings link up and populates feedback/PV/inputs */
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_DATA;
    mock_next_rx.jointFeedback[0] = 200;
    mock_next_rx.processVariable[0] = 25.5f;
    mock_next_rx.inputs = 0x0005;
    stamp_rx_crc(&mock_next_rx);
    spi_read();

    check(b_SPIstatus == 1, "valid PRU_DATA sets SPIstatus=1");
    check(s_count[0] == 200, "valid PRU_DATA updates count[0]");
    check(fabs(f_pos_fb[0] - 2.0) < 1e-5, "valid PRU_DATA updates pos_fb[0]");
    check(fabs(f_processVariable[0] - 25.5) < 1e-4, "valid PRU_DATA updates processVariable[0]");
    check(b_inputs[0] == 1 && b_inputs[DIGITAL_INPUTS] == 0 && b_inputs[1] == 0 && b_inputs[DIGITAL_INPUTS + 1] == 1,
          "valid PRU_DATA updates inputs and inverted inputs");
    check(u_crcErrors == 0 && u_badCount == 0, "valid PRU_DATA leaves error counters at 0");

    /* Single corrupted PRU_DATA: rejected, dead-reckons, does not overwrite PV/inputs */
    data->freq[0] = 10000.0f; /* 10 steps per 1 ms tick */
    mock_next_rx.jointFeedback[0] = 999999;
    mock_next_rx.processVariable[0] = 999.0f;
    mock_next_rx.inputs = 0xFFFF;
    stamp_rx_crc(&mock_next_rx);
    mock_next_rx.rxBuffer[6] ^= 0x01; /* bit flip in jointFeedback[0] */
    spi_read();

    check(u_crcErrors == 1, "corrupted PRU_DATA increments SPI-crc-errors");
    check(u_badCount == 1 && u_badRunMax == 1, "corrupted PRU_DATA increments badCount & badRunMax");
    check(b_SPIstatus == 1, "single CRC error keeps SPIstatus=1");
    check(s_count[0] == 210, "single CRC error invokes dead_reckon (+10 counts)");
    check(fabs(f_processVariable[0] - 25.5) < 1e-4, "corrupted PRU_DATA does not overwrite PV");

    /* Corrupted PRU_OVERTEMP must NOT latch PRUovertemp */
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_OVERTEMP;
    mock_next_rx.processVariable[0] = 120.0f;
    stamp_rx_crc(&mock_next_rx);
    mock_next_rx.crc ^= 0x10;
    spi_read();
    check(b_PRUovertemp == 0 && b_SPIstatus == 1, "corrupted PRU_OVERTEMP does not latch overtemp");
    check(u_crcErrors == 2 && u_badCount == 2 && u_badRunMax == 2, "corrupted PRU_OVERTEMP counted as CRC error");

    /* Corrupted PRU_ESTOP must NOT drop SPIstatus on single glitch */
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_ESTOP;
    stamp_rx_crc(&mock_next_rx);
    mock_next_rx.crc ^= 0x01;
    spi_read();
    check(b_SPIstatus == 1 && u_crcErrors == 3, "corrupted PRU_ESTOP rejected by CRC-8");

    /* PRU_UPLOAD reply is exempted from crcErrors (still counted as unexpected header) */
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_UPLOAD;
    mock_next_rx.rxBuffer[63] = remora_crc8(mock_next_rx.rxBuffer, SPIBUFSIZE - 1) ^ 0xFF;
    spi_read();
    check(u_crcErrors == 3, "PRU_UPLOAD exempted from SPI-crc-errors");
    check(u_badCount == 4, "PRU_UPLOAD counted in badCount as unexpected header");

    /* bad_reply_max consecutive CRC failures drop SPIstatus */
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    bad_reply_max = 4;
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_DATA;
    stamp_rx_crc(&mock_next_rx);
    mock_next_rx.crc ^= 0x01;
    for (int i = 0; i < 3; i++) spi_read();
    check(b_SPIstatus == 1 && u_crcErrors == 3 && u_badRunMax == 3, "bad_reply_max-1 CRC errors keep SPIstatus=1");
    spi_read();
    check(b_SPIstatus == 0 && u_crcErrors == 4 && u_badRunMax == 4, "bad_reply_max CRC errors drop SPIstatus=0");

    /* Valid PRU_OVERTEMP latches PRUovertemp and drops SPIstatus */
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_OVERTEMP;
    mock_next_rx.processVariable[0] = 95.0f;
    stamp_rx_crc(&mock_next_rx);
    spi_read();
    check(b_PRUovertemp == 1 && b_SPIstatus == 0 && fabs(f_processVariable[0] - 95.0) < 1e-4,
          "valid PRU_OVERTEMP latches overtemp, drops status, updates PV");

    /* Valid PRU_ESTOP drops SPIstatus */
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_ESTOP;
    stamp_rx_crc(&mock_next_rx);
    spi_read();
    check(b_SPIstatus == 0 && u_badHeader == PRU_ESTOP && u_crcErrors == 0,
          "valid PRU_ESTOP drops status without incrementing crcErrors");

    /* Host spi_transfer() failure: dead_reckon then drop at XFER_FAIL_MAX */
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    data->pos_scale[0] = 100.0;
    data->freq[0] = 5000.0f; /* +5 counts/ms */
    mock_xfer_return = 0;
    spi_read();
    spi_read();
    check(b_SPIstatus == 1 && u_xferErrors == 2 && s_count[0] == 10,
          "host xfer failures < XFER_FAIL_MAX dead-reckon and keep status");
    spi_read();
    check(b_SPIstatus == 0 && u_xferErrors == 3, "XFER_FAIL_MAX host xfer failures drop SPIstatus");

    /* Spike filter (M=250, n=2) on valid PRU_DATA */
    reset_state();
    b_SPIenable = 1;
    b_SPIstatus = 1;
    memset(&mock_next_rx, 0, sizeof(mock_next_rx));
    mock_next_rx.header = PRU_DATA;
    mock_next_rx.jointFeedback[0] = 100;
    stamp_rx_crc(&mock_next_rx);
    spi_read();
    check(s_count[0] == 100, "spike filter baseline count=100");

    mock_next_rx.jointFeedback[0] = 500; /* jump of 400 > 250 */
    stamp_rx_crc(&mock_next_rx);
    spi_read();
    check(s_count[0] == 100, "spike filter holds count on 1st jump");
    spi_read();
    check(s_count[0] == 100, "spike filter holds count on 2nd jump");
    spi_read();
    check(s_count[0] == 500, "spike filter accepts real jump on 3rd consecutive cycle");
}

/* -------------------------------------------------------------------------
 * 4. update_freq() unit tests
 * ------------------------------------------------------------------------- */
static void test_update_freq(void)
{
    reset_state();
    b_stepperEnable[0] = 1;
    data->pos_scale[0] = 100.0;
    data->maxvel[0]    = 500.0;
    data->maxaccel[0]  = 0.0; /* unlimited accel */

    /* Default pgain = 20.0, default ff1gain = 1.0, default deadband = 1/100 = 0.01 */
    f_pos_cmd[0] = 1.0;
    data->prev_cmd[0] = 1.0; /* zero cmd_d so we isolate pgain */
    f_pos_fb[0]  = 0.0;
    update_freq(data, 1000000L);
    /* error = 1.0 - 0.0 - 0.01 = 0.99; vel = 20.0 * 0.99 * 100 = 1980 steps/s */
    check(fabs(data->freq[0] - 1980.0) < 1e-2, "update_freq uses default pgain=20.0");

    /* Explicit pgain override */
    f_pgain[0] = 5.0;
    update_freq(data, 1000000L);
    check(fabs(data->freq[0] - 495.0) < 1e-2, "update_freq respects explicit pgain override");

    /* Explicit deadband suppresses small error */
    f_deadband[0] = 1.5;
    update_freq(data, 1000000L);
    check(fabs(data->freq[0]) < 1e-6, "update_freq deadband zeroes error within band");

    /* ff1gain feedforward term */
    reset_state();
    b_stepperEnable[0] = 1;
    data->pos_scale[0] = 100.0;
    f_pos_cmd[0] = 0.1;
    f_pos_fb[0]  = 0.1; /* zero error, isolate ff1 */
    data->prev_cmd[0] = 0.0; /* cmd_d = 100 mm/s */
    f_ff1gain[0] = 0.5;
    update_freq(data, 1000000L);
    /* vel = 100 * 0.5 * 100 = 5000 steps/s */
    check(fabs(data->freq[0] - 5000.0) < 1e-2, "update_freq applies explicit ff1gain");

    /* Velocity mode */
    reset_state();
    b_stepperEnable[0] = 1;
    data->pos_mode[0]  = 0;
    data->pos_scale[0] = 80.0;
    f_vel_cmd[0]       = 25.0;
    update_freq(data, 1000000L);
    check(fabs(data->freq[0] - 2000.0) < 1e-2, "update_freq velocity mode scales vel_cmd");

    /* maxvel and maxaccel clamping */
    reset_state();
    b_stepperEnable[0] = 1;
    data->pos_mode[0]  = 0;
    data->pos_scale[0] = 100.0;
    data->maxvel[0]    = 50.0;   /* 5000 steps/s */
    data->maxaccel[0]  = 1000.0; /* 100000 steps/s^2 => 100 steps/s per ms */
    f_vel_cmd[0]       = 200.0;
    update_freq(data, 1000000L);
    check(fabs(data->freq[0] - 100.0) < 1e-2, "update_freq clamps acceleration to maxaccel*dt");
    for (int k = 0; k < 100; k++) update_freq(data, 1000000L);
    check(fabs(data->freq[0] - 5000.0) < 1e-2, "update_freq clamps velocity to maxvel*pos_scale");

    /* stepperEnable == 0 forces freq to 0 */
    b_stepperEnable[0] = 0;
    update_freq(data, 1000000L);
    check(fabs(data->freq[0]) < 1e-6 && fabs(f_freq_cmd[0]) < 1e-6,
          "update_freq forces freq=0 when stepperEnable==0");
}

/* -------------------------------------------------------------------------
 * 5. Genuine closed-loop plant simulation (step + trapezoidal ramp, 1 ms & 2 ms delay)
 * ------------------------------------------------------------------------- */
typedef struct {
    double max_lag;
    double cruise_end_lag;
    double overshoot;
    double final_err;
    double err_at_200ms;
    int    tx_crc_bad;
} sim_result_t;

static sim_result_t run_step_sim(int sf, double pgain_val, double target_mm)
{
    reset_state();
    mock_plant_mode    = 1;
    single_frame       = sf;
    b_SPIenable        = 1;
    b_SPIstatus        = 1;
    b_stepperEnable[0] = 1;
    data->pos_scale[0] = 160.0; /* 160 steps/mm */
    data->maxvel[0]    = 200.0; /* mm/s */
    data->maxaccel[0]  = 2000.0;/* mm/s^2 */
    f_pgain[0]         = pgain_val;
    /* Pre-set prev_cmd = target_mm so this is a pure disturbance/step error (no ff1 impulse) */
    f_pos_cmd[0]       = target_mm;
    data->prev_cmd[0]  = target_mm;

    sim_result_t r = {0, 0, 0, 0, 0, 0};
    for (int t = 0; t < 400; t++)
    {
        spi_read();
        update_freq(data, 1000000L);
        spi_write();
        plant_steps[0] += plant_freq[0] * 0.001;

        double actual_mm = plant_steps[0] / data->pos_scale[0];
        double err = fabs(target_mm - actual_mm);
        if (actual_mm - target_mm > r.overshoot) r.overshoot = actual_mm - target_mm;
        if (t == 199) r.err_at_200ms = err;
        r.final_err = err;
    }
    r.tx_crc_bad = mock_tx_crc_bad;
    return r;
}

static sim_result_t run_trapezoid_sim(int sf, double pgain_val)
{
    /* 0 -> 40 mm: v = 100 mm/s, a = 1000 mm/s^2
     * 100 ms accel (5 mm), 300 ms cruise (30 mm), 100 ms decel (5 mm), 250 ms settle */
    reset_state();
    mock_plant_mode    = 1;
    single_frame       = sf;
    b_SPIenable        = 1;
    b_SPIstatus        = 1;
    b_stepperEnable[0] = 1;
    data->pos_scale[0] = 160.0;
    data->maxvel[0]    = 200.0;
    data->maxaccel[0]  = 2000.0;
    f_pgain[0]         = pgain_val;

    sim_result_t r = {0, 0, 0, 0, 0, 0};
    const double target = 40.0;
    double prev_actual = 0.0;
    double prev_vel = 0.0;
    int late_oscillations = 0;

    for (int ms = 1; ms <= 750; ms++)
    {
        double t = ms * 0.001;
        double cmd;
        if (t <= 0.1)
            cmd = 0.5 * 1000.0 * t * t;
        else if (t <= 0.4)
            cmd = 5.0 + 100.0 * (t - 0.1);
        else if (t <= 0.5)
        {
            double td = t - 0.4;
            cmd = 35.0 + 100.0 * td - 0.5 * 1000.0 * td * td;
        }
        else
            cmd = target;

        f_pos_cmd[0] = cmd;
        spi_read();
        update_freq(data, 1000000L);
        spi_write();
        plant_steps[0] += plant_freq[0] * 0.001;

        double actual_mm = plant_steps[0] / data->pos_scale[0];
        /* LinuxCNC following error is |pos_cmd - pos_fb| */
        double ferr = fabs(cmd - f_pos_fb[0]);
        if (ferr > r.max_lag) r.max_lag = ferr;
        if (ms == 400) r.cruise_end_lag = ferr;
        if (actual_mm - target > r.overshoot) r.overshoot = actual_mm - target;
        if (ms > 600)
        {
            double vel = actual_mm - prev_actual;
            if (prev_vel * vel < -1e-9) late_oscillations++;
            prev_vel = vel;
        }
        prev_actual = actual_mm;
        r.final_err = fabs(target - actual_mm);
    }
    r.tx_crc_bad = mock_tx_crc_bad;
    if (late_oscillations > 0) r.overshoot += 100.0;
    return r;
}

static void test_closed_loop_pgain(void)
{
    const double step_tol = 2.0 / 160.0; /* 2 steps = 0.0125 mm */

    /* 1 ms delay (single_frame = 0) step response */
    sim_result_t s0_new = run_step_sim(0, 0.0, 1.0); /* default pgain = 20.0 */
    sim_result_t s0_old = run_step_sim(0, 1.0, 1.0); /* legacy pgain = 1.0 */
    check(s0_new.tx_crc_bad == 0 && s0_old.tx_crc_bad == 0, "step sim (1 ms): zero TX CRC errors");
    check(s0_new.overshoot <= step_tol, "step sim (1 ms, pgain=20): zero overshoot");
    check(s0_new.final_err <= step_tol, "step sim (1 ms, pgain=20): settles within deadband");
    check(s0_new.err_at_200ms < 0.05 && s0_new.err_at_200ms < s0_old.err_at_200ms * 0.1,
          "step sim (1 ms): default pgain=20 settles >10x tighter at 200 ms than pgain=1");

    /* 2 ms delay (single_frame = 1) step response */
    sim_result_t s1_new = run_step_sim(1, 0.0, 1.0);
    sim_result_t s1_old = run_step_sim(1, 1.0, 1.0);
    check(s1_new.tx_crc_bad == 0 && s1_old.tx_crc_bad == 0, "step sim (2 ms): zero TX CRC errors");
    check(s1_new.overshoot <= step_tol, "step sim (2 ms, pgain=20): zero overshoot");
    check(s1_new.final_err <= step_tol, "step sim (2 ms, pgain=20): settles within deadband");
    check(s1_new.err_at_200ms < 0.05 && s1_new.err_at_200ms < s1_old.err_at_200ms * 0.1,
          "step sim (2 ms): default pgain=20 settles >10x tighter at 200 ms than pgain=1");

    /* Trapezoidal ramp with 1 ms (sf=0) and 2 ms (sf=1) delay */
    sim_result_t t0_new = run_trapezoid_sim(0, 0.0);
    sim_result_t t0_old = run_trapezoid_sim(0, 1.0);
    check(t0_new.tx_crc_bad == 0, "trapezoid sim (1 ms): zero TX CRC errors");
    check(t0_new.overshoot < 0.05, "trapezoid sim (1 ms, pgain=20): bounded overshoot & zero oscillation");
    check(t0_new.final_err <= step_tol, "trapezoid sim (1 ms, pgain=20): final error within deadband");
    check(t0_new.cruise_end_lag < t0_old.cruise_end_lag * 0.25,
          "trapezoid sim (1 ms): default pgain=20 cuts steady-state cruise lag by >4x vs pgain=1");

    sim_result_t t1_new = run_trapezoid_sim(1, 0.0);
    sim_result_t t1_old = run_trapezoid_sim(1, 1.0);
    check(t1_new.tx_crc_bad == 0, "trapezoid sim (2 ms): zero TX CRC errors");
    check(t1_new.overshoot < 0.15, "trapezoid sim (2 ms, pgain=20): bounded decel overshoot & zero oscillation");
    check(t1_new.final_err <= step_tol, "trapezoid sim (2 ms, pgain=20): final error within deadband");
    check(t1_new.cruise_end_lag < t1_old.cruise_end_lag * 0.25 && t1_new.final_err < t1_old.final_err,
          "trapezoid sim (2 ms): default pgain=20 cuts steady-state cruise lag by >4x & final err vs pgain=1");

    printf("  info: 2ms trapezoid cruise_end_lag: pgain=20 -> %.4f mm (final %.4f mm, overshoot %.4f mm) vs pgain=1 -> %.4f mm (final %.4f mm)\n",
           t1_new.cruise_end_lag, t1_new.final_err, t1_new.overshoot, t1_old.cruise_end_lag, t1_old.final_err);
}

int main(void)
{
    test_layout_and_crc_vectors();
    test_tx_crc_stamping();
    test_spi_read_crc_and_faults();
    test_update_freq();
    test_closed_loop_pgain();
    return failures ? 1 : 0;
}
